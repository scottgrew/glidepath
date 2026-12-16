#include "sim/plant.hpp"

#include "fsw/types.hpp"
#include "fsw/units.hpp"

#include <FGFDMExec.h>
#include <FGJSBBase.h>
#include <initialization/FGTrim.h>
#include <simgear/props/props.hxx>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

namespace glidepath::sim {
namespace {

using fsw::ActuatorCommands;
using fsw::kFoot;
using fsw::VehicleState;

// JSBSim property, our member, lower limit (the upper limit is always 1).
constexpr auto kCommands =
    std::to_array<std::tuple<const char*, double ActuatorCommands::*, double>>({
        {"fcs/elevator-cmd-norm", &ActuatorCommands::elevator, -1.0},
        {"fcs/aileron-cmd-norm", &ActuatorCommands::aileron, -1.0},
        {"fcs/rudder-cmd-norm", &ActuatorCommands::rudder, -1.0},
        {"fcs/throttle-cmd-norm", &ActuatorCommands::throttle, 0.0},
        {"fcs/flap-cmd-norm", &ActuatorCommands::flaps, 0.0},
        {"fcs/left-brake-cmd-norm", &ActuatorCommands::brakes, 0.0},
        {"fcs/right-brake-cmd-norm", &ActuatorCommands::brakes, 0.0},
    });

// JSBSim property, our member, factor into SI units.
constexpr auto kState =
    std::to_array<std::tuple<const char*, double VehicleState::*, double>>({
        {"simulation/sim-time-sec", &VehicleState::time_s, 1.0},
        {"position/lat-geod-rad", &VehicleState::latitude_rad, 1.0},
        {"position/long-gc-rad", &VehicleState::longitude_rad, 1.0},
        {"position/h-sl-meters", &VehicleState::altitude_m, 1.0},
        {"attitude/phi-rad", &VehicleState::roll_rad, 1.0},
        {"attitude/theta-rad", &VehicleState::pitch_rad, 1.0},
        {"attitude/psi-rad", &VehicleState::heading_rad, 1.0},
        {"velocities/p-rad_sec", &VehicleState::roll_rate_rad_s, 1.0},
        {"velocities/q-rad_sec", &VehicleState::pitch_rate_rad_s, 1.0},
        {"velocities/r-rad_sec", &VehicleState::yaw_rate_rad_s, 1.0},
        {"velocities/vc-fps", &VehicleState::calibrated_airspeed_m_s, kFoot},
        {"velocities/h-dot-fps", &VehicleState::climb_rate_m_s, kFoot},
        {"velocities/v-north-fps", &VehicleState::north_velocity_m_s, kFoot},
        {"velocities/v-east-fps", &VehicleState::east_velocity_m_s, kFoot},
        {"position/h-agl-ft", &VehicleState::height_above_ground_m, kFoot},
    });

SGPropertyNode* RequireNode(const JSBSim::FGFDMExec& fdm,
                            const std::string& path) {
  SGPropertyNode* const node = fdm.GetPropertyManager()->GetNode(path);
  if (node == nullptr) {
    throw std::runtime_error(std::format("JSBSim has no property {}", path));
  }
  return node;
}

}  // namespace

Plant::Plant(const std::filesystem::path& jsbsim_root,
             const InitialCondition& ic, bool stream_to_flightgear) {
  // JSBSim prints a banner and trim progress unless its debug level is 0.
  // A JSBSIM_DEBUG environment variable set by the user still wins.
  if (std::getenv("JSBSIM_DEBUG") == nullptr) JSBSim::FGJSBBase::debug_lvl = 0;

  if (!std::filesystem::exists(jsbsim_root / "aircraft/c172p/c172p.xml")) {
    throw std::runtime_error(std::format(
        "no JSBSim aircraft data at {}: expected aircraft/c172p/c172p.xml "
        "under it",
        jsbsim_root.string()));
  }
  fdm_ = std::make_unique<JSBSim::FGFDMExec>();
  fdm_->SetRootDir(SGPath(jsbsim_root.string()));
  fdm_->SetAircraftPath(SGPath("aircraft"));
  fdm_->SetEnginePath(SGPath("engine"));
  fdm_->SetSystemsPath(SGPath("systems"));
  if (!fdm_->LoadModel("c172p")) {
    throw std::runtime_error(std::format("JSBSim failed to load c172p from {}",
                                         jsbsim_root.string()));
  }
  if (stream_to_flightgear &&
      !fdm_->SetOutputDirectives(SGPath("data_output/flightgear.xml"))) {
    throw std::runtime_error(
        "JSBSim could not load data_output/flightgear.xml");
  }
  Start(ic);

  for (const auto& [property, member, low] : kCommands) {
    commands_.push_back(RequireNode(*fdm_, property));
  }
  for (const auto& [property, member, scale] : kState) {
    state_.push_back(RequireNode(*fdm_, property));
  }
  for (std::size_t i = 0; i < wheels_.size(); ++i) {
    wheels_.at(i) = RequireNode(*fdm_, std::format("gear/unit[{}]/WOW", i));
    specific_force_.at(i) =
        RequireNode(*fdm_, std::format("accelerations/a-pilot-{}-ft_sec2",
                                       std::string_view("xyz").at(i)));
  }
  steer_ = RequireNode(*fdm_, "fcs/steer-cmd-norm");
}

Plant::~Plant() = default;

// Sets the initial condition with the engine running, and trims.
void Plant::Start(const InitialCondition& ic) {
  fdm_->Setdt(1.0 / kRateHz);
  const std::shared_ptr<JSBSim::FGInitialCondition> init = fdm_->GetIC();
  init->SetGeodLatitudeRadIC(ic.position.latitude_rad);
  init->SetLongitudeRadIC(ic.position.longitude_rad);
  init->SetTerrainElevationFtIC(ic.terrain_elevation_m * (1.0 / kFoot));
  init->SetAltitudeASLFtIC(ic.altitude_m * (1.0 / kFoot));
  init->SetVcalibratedKtsIC(ic.calibrated_airspeed_m_s * (1.0 / fsw::kKnot));
  init->SetPsiRadIC(ic.heading_rad);
  init->SetFlightPathAngleRadIC(0.0);
  // Wind goes in the initial condition: trim re-initialises the atmosphere
  // from it, so wind set as a property before trim is cleared.
  const double wind_fps = -ic.wind.speed_m_s * (1.0 / kFoot);
  init->SetWindNEDFpsIC(wind_fps * std::cos(ic.wind.from_rad),
                        wind_fps * std::sin(ic.wind.from_rad), 0.0);

  fdm_->SetPropertyValue("fcs/mixture-cmd-norm", 1.0);
  fdm_->SetPropertyValue("propulsion/magneto_cmd", 3.0);
  if (!fdm_->RunIC()) {
    throw std::runtime_error("JSBSim rejected the initial condition");
  }
  fdm_->SetPropertyValue("propulsion/set-running", -1.0);

  if (ic.on_ground) {
    for (const auto& [property, member, low] : kCommands) {
      fdm_->SetPropertyValue(property, 0.0);
    }
    return;
  }
  try {
    fdm_->DoTrim(JSBSim::tFull);
  } catch (const JSBSim::BaseException& e) {
    throw std::runtime_error(
        std::format("trim failed at {:.1f} m and {:.1f} m/s: {}", ic.altitude_m,
                    ic.calibrated_airspeed_m_s, e.what()));
  }
}

fsw::ActuatorCommands Plant::trim_commands() const {
  // Trim also sets fcs/pitch-trim-cmd-norm; elevator 0 means "at trim".
  ActuatorCommands controls{};
  for (std::size_t i = 0; i < kCommands.size(); ++i) {
    controls.*std::get<1>(kCommands.at(i)) = commands_[i]->getDoubleValue();
  }
  return controls;
}

void Plant::step(const fsw::ActuatorCommands& controls) {
  for (const auto& [name, member] : fsw::kCommandFields) {
    if (!std::isfinite(controls.*member)) {
      throw std::invalid_argument(
          std::format("control {} is not finite", name));
    }
  }
  for (std::size_t i = 0; i < kCommands.size(); ++i) {
    const auto& [property, member, low] = kCommands.at(i);
    commands_[i]->setDoubleValue(std::clamp(controls.*member, low, 1.0));
  }
  steer_->setDoubleValue(std::clamp(-controls.rudder, -1.0, 1.0));
  if (!fdm_->Run()) {
    throw std::runtime_error(
        std::format("JSBSim stopped at t = {} s", fdm_->GetSimTime()));
  }
}

fsw::VehicleState Plant::truth() const {
  VehicleState state{};
  for (std::size_t i = 0; i < kState.size(); ++i) {
    const auto& [property, member, scale] = kState.at(i);
    state.*member = state_[i]->getDoubleValue() * scale;
  }
  const auto on_ground = [this](std::size_t wheel) {
    return wheels_.at(wheel)->getDoubleValue() > 0.5;
  };
  state.main_gear_on_ground = on_ground(1) || on_ground(2);
  state.nose_gear_on_ground = on_ground(0);
  return state;
}

Eigen::Vector3d Plant::specific_force() const {
  return Eigen::Vector3d(specific_force_[0]->getDoubleValue(),
                         specific_force_[1]->getDoubleValue(),
                         specific_force_[2]->getDoubleValue()) *
         kFoot;
}

}  // namespace glidepath::sim
