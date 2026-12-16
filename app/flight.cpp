#include "app/flight.hpp"

#include "fsw/autopilot.hpp"
#include "fsw/estimator.hpp"
#include "fsw/geodesy.hpp"
#include "fsw/guidance.hpp"
#include "fsw/landing.hpp"
#include "fsw/runway.hpp"
#include "fsw/takeoff.hpp"
#include "fsw/types.hpp"
#include "fsw/units.hpp"
#include "sim/plant.hpp"
#include "sim/sensors.hpp"

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <variant>

namespace glidepath::app {
namespace {

using fsw::kDegree;
using fsw::kFoot;
using fsw::kKnot;

constexpr int kStepsPerCycle =
    static_cast<int>(sim::kRateHz / fsw::kControlRateHz);
static_assert(
    kStepsPerCycle * fsw::kControlRateHz == sim::kRateHz,
    "the simulator rate must be a whole multiple of the control rate");

// The straight-in approach, joined by way of an en-route fix and an initial
// fix 8 nm out.
fsw::FlightPlan JoinFinal(const fsw::RunwayAxis& runway) {
  fsw::FlightPlan plan = fsw::StraightIn(runway);
  const fsw::GeoPoint enroute{.latitude_rad = 37.330 * kDegree,
                              .longitude_rad = -121.970 * kDegree};
  plan.waypoints.insert(
      plan.waypoints.begin(),
      {{.position = plan.frame.ToLocal(enroute),
        .altitude_m = 3000.0 * kFoot,
        .calibrated_airspeed_m_s = 100.0 * kKnot},
       {.position = -8.0 * fsw::kNauticalMile * runway.direction,
        .altitude_m = 2000.0 * kFoot,
        .calibrated_airspeed_m_s = 80.0 * kKnot}});
  return plan;
}

// The runway heading, to a point 5 km past the far end.
fsw::FlightPlan ClimbOut(const fsw::RunwayAxis& runway) {
  return {.frame = runway.frame,
          .waypoints = {
              {.position = (runway.length_m + 5000.0) * runway.direction,
               .altitude_m = runway.elevation_m + fsw::kTakeoff.target_height_m,
               .calibrated_airspeed_m_s = fsw::kTakeoff.climb_airspeed_m_s}}};
}

using Mode =
    std::variant<std::monostate, fsw::Guidance, fsw::Landing, fsw::Takeoff>;

Mode StartMode(Mission mission, const fsw::VehicleState& state) {
  const fsw::RunwayAxis runway(fsw::kPaloAlto31);
  switch (mission) {
    case Mission::kTargets:
      break;
    case Mission::kApproach:
      return fsw::StartPlan(JoinFinal(runway), state);
    case Mission::kLand:
      return fsw::Landing{
          .runway = runway,
          .guidance = fsw::StartPlan(fsw::StraightIn(runway), state)};
    case Mission::kTakeOff:
      return fsw::Takeoff{.runway = runway,
                          .guidance = fsw::StartPlan(ClimbOut(runway), state)};
  }
  return {};
}

// The flight software: the mode sets the targets, the autopilot flies them.
struct Pilot {
  fsw::ActuatorCommands Update(const fsw::VehicleState& state) {
    fsw::Step step{.targets = targets};
    if (auto* const guidance = std::get_if<fsw::Guidance>(&mode)) {
      step.targets = guidance->Update(state);
    } else if (auto* const landing = std::get_if<fsw::Landing>(&mode)) {
      step = landing->Update(state, autopilot.last_commands.throttle);
    } else if (auto* const takeoff = std::get_if<fsw::Takeoff>(&mode)) {
      step = takeoff->Update(state);
    }
    done = step.done;
    if (step.ground) {
      return *step.ground;
    }
    targets = step.targets;
    fsw::ActuatorCommands commands = autopilot.Update(targets, state);
    commands.rudder = step.rudder.value_or(commands.rudder);
    return commands;
  }

  fsw::Autopilot autopilot;
  Mode mode;
  fsw::Targets targets;
  bool done = false;
};

void Step(sim::Plant& plant, const fsw::ActuatorCommands& commands, int steps) {
  for (int step = 0; step < steps; ++step) {
    plant.step(commands);
  }
}

void Apply(const TargetChange& change, fsw::Targets& targets) {
  targets.altitude_m = change.altitude_m.value_or(targets.altitude_m);
  targets.heading_rad = change.heading_rad.value_or(targets.heading_rad);
  targets.calibrated_airspeed_m_s =
      change.calibrated_airspeed_m_s.value_or(targets.calibrated_airspeed_m_s);
}

}  // namespace

void Fly(const Scenario& scenario, const std::filesystem::path& jsbsim_root,
         const std::function<void(const CycleRecord&)>& record,
         const FlightOptions& options) {
  const sim::InitialCondition& start = scenario.start;
  sim::Plant plant(jsbsim_root, start, options.stream_to_flightgear);
  if (start.on_ground) {
    Step(plant, {}, static_cast<int>(2.0 * sim::kRateHz));  // Settle the gear.
  }
  fsw::VehicleState truth = plant.truth();
  fsw::ActuatorCommands commands = plant.trim_commands();
  Pilot pilot{
      .autopilot = {.trim = {.commands = commands,
                             .pitch_rad = truth.pitch_rad,
                             .calibrated_airspeed_m_s =
                                 truth.calibrated_airspeed_m_s}},
      .mode = StartMode(scenario.mission, truth),
      .targets = {.altitude_m = start.altitude_m,
                  .heading_rad = start.heading_rad,
                  .calibrated_airspeed_m_s = start.calibrated_airspeed_m_s}};

  const bool estimating = options.state_source.value_or(
                              scenario.state_source) == StateSource::kEstimate;
  sim::SensorModel sensors(options.sensor_seed);
  fsw::Estimator estimator{.terrain_elevation_m = start.terrain_elevation_m};
  if (estimating) {
    sensors.Sample(truth, plant.specific_force());  // The trimmed state's.
  }
  record({.truth = truth,
          .estimate = truth,
          .targets = pilot.targets,
          .commands = commands});

  const std::int64_t cycles =
      std::llround(scenario.duration_s * fsw::kControlRateHz);
  auto change = scenario.changes.begin();
  for (std::int64_t cycle = 0; cycle < cycles; ++cycle) {
    const double time_s = static_cast<double>(cycle) / fsw::kControlRateHz;
    for (; change != scenario.changes.end() && change->at_s <= time_s + 1e-9;
         ++change) {
      Apply(*change, pilot.targets);
    }
    const std::optional<fsw::VehicleState> estimate =
        estimating
            ? estimator.Update(sensors.Sample(truth, plant.specific_force()))
            : truth;
    const bool was_done = pilot.done;
    if (estimate) {
      commands = pilot.Update(*estimate);  // Without one, the last are held.
    }
    Step(plant, commands, kStepsPerCycle);
    truth = plant.truth();
    record({.truth = truth,
            .estimate = estimate,
            .targets = pilot.targets,
            .commands = commands});
    if (was_done) {
      break;
    }
  }
}

}  // namespace glidepath::app
