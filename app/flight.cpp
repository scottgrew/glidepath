#include "app/flight.hpp"
#include "fsw/autopilot.hpp"
#include "fsw/geodesy.hpp"
#include "fsw/guidance.hpp"
#include "fsw/ground.hpp"
#include "fsw/landing.hpp"
#include "fsw/runway.hpp"
#include "fsw/estimator.hpp"
#include "fsw/measurements.hpp"
#include "fsw/sensor_specs.hpp"
#include "fsw/takeoff.hpp"
#include "fsw/types.hpp"
#include "fsw/units.hpp"
#include "sim/plant.hpp"
#include "sim/sensors.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <functional>
#include <optional>
#include <ranges>
#include <span>
#include <stdexcept>
#include <string_view>

namespace glidepath::app {
namespace {

struct RunwayAxis {
  fsw::LocalPoint u_hat;
  double length_m;
  double course_rad;  // atan2 of the far end; the crosswinds are set from it.
};

RunwayAxis Runway31Axis() noexcept {
  const fsw::LocalPoint far =
      fsw::ToLocal(fsw::kPaloAlto31.far_end, fsw::kPaloAlto31.threshold);
  const double length = std::hypot(far.north_m, far.east_m);
  const fsw::LocalPoint u_hat{.north_m = far.north_m / length,
                              .east_m = far.east_m / length};
  return RunwayAxis{.u_hat = u_hat,
                    .length_m = length,
                    .course_rad = std::atan2(far.east_m, far.north_m)};
}

sim::InitialCondition AutolandStart(const sim::Wind& wind) noexcept {
  const RunwayAxis runway = Runway31Axis();
  const fsw::LocalPoint faf{
      .north_m = -4.0 * fsw::kNauticalMile * runway.u_hat.north_m,
      .east_m = -4.0 * fsw::kNauticalMile * runway.u_hat.east_m};
  const fsw::GeoPoint position = fsw::ToGeo(faf, fsw::kPaloAlto31.threshold);
  return sim::InitialCondition{
      .latitude_rad = position.latitude_rad,
      .longitude_rad = position.longitude_rad,
      .altitude_m = 1300.0 * fsw::kFoot,
      .calibrated_airspeed_m_s = 80.0 * fsw::kKnot,
      .heading_rad = std::atan2(runway.u_hat.east_m, runway.u_hat.north_m),
      .terrain_elevation_m = 6.7 * fsw::kFoot,
      .wind = wind};
}

sim::InitialCondition TakeoffStart() noexcept {
  const RunwayAxis runway = Runway31Axis();
  return sim::InitialCondition{
      .latitude_rad = fsw::kPaloAlto31.threshold.latitude_rad,
      .longitude_rad = fsw::kPaloAlto31.threshold.longitude_rad,
      .altitude_m = fsw::kPaloAlto31.elevation_m,
      .calibrated_airspeed_m_s = 0.0,
      .heading_rad = std::atan2(runway.u_hat.east_m, runway.u_hat.north_m),
      .terrain_elevation_m = fsw::kPaloAlto31.elevation_m,
      .on_ground = true};
}

struct AutolandEntry {
  std::string_view name;
  std::string_view description;
  sim::Wind wind;
};

Scenario AutolandScenario(const AutolandEntry& entry) noexcept {
  return Scenario{.name = entry.name,
                  .description = entry.description,
                  .start = AutolandStart(entry.wind),
                  .duration_s = 400.0,
                  .changes = {},
                  .make_plan = &PaloAltoAutolandPlan,
                  .land = true,
                  .state_source = StateSource::kEstimate};
}

}  // namespace

const std::array<Scenario, 12>& Scenarios() noexcept {
  static const std::array<Scenario, 12> kScenarios{{
      {.name = "hold",
       .description = "Holds level cruise at 4000 ft and 100 kt, heading east",
       .start = kCruise,
       .duration_s = 60.0,
       .changes = {}},
      {.name = "climb",
       .description = "Climbs 500 ft",
       .start = kCruise,
       .duration_s = 90.0,
       .changes = kClimb},
      {.name = "turn",
       .description = "Turns right from heading 090 to 180",
       .start = kCruise,
       .duration_s = 60.0,
       .changes = kTurn},
      {.name = "slow",
       .description = "Slows from 100 to 90 kt",
       .start = kCruise,
       .duration_s = 60.0,
       .changes = kSlow},
      {.name = "tour",
       .description =
           "Climbs, turns, slows, then descends and turns back up to "
           "speed over five minutes",
       .start = kCruise,
       .duration_s = 300.0,
       .changes = kTour},
      {.name = "approach",
       .description = "Flies a flight plan onto final for Palo Alto runway 31 "
                      "and makes a low pass",
       .start = kCruise,
       .duration_s = 700.0,
       .changes = {},
       .make_plan = &PaloAltoApproach},
      AutolandScenario({.name = "autoland",
                        .description = "Lands on Palo Alto runway 31 from the "
                                       "final approach fix",
                        .wind = {}}),
      AutolandScenario(
          {.name = "autoland_xwind_left_10",
           .description = "Autoland with 10 kt crosswind from the left of the "
                          "landing direction",
           .wind = {.speed_m_s = 10.0 * fsw::kKnot,
                    .from_rad =
                        Runway31Axis().course_rad - 90.0 * fsw::kDegree}}),
      AutolandScenario(
          {.name = "autoland_xwind_right_10",
           .description = "Autoland with 10 kt crosswind from the right of the "
                          "landing direction",
           .wind = {.speed_m_s = 10.0 * fsw::kKnot,
                    .from_rad =
                        Runway31Axis().course_rad + 90.0 * fsw::kDegree}}),
      AutolandScenario({.name = "autoland_xwind_left_5",
                        .description =
                            "Autoland with 5 kt crosswind from the left of the "
                            "landing direction",
                        .wind = {.speed_m_s = 5.0 * fsw::kKnot,
                                 .from_rad = Runway31Axis().course_rad -
                                             90.0 * fsw::kDegree}}),
      AutolandScenario(
          {.name = "autoland_xwind_right_5",
           .description = "Autoland with 5 kt crosswind from the right of the "
                          "landing direction",
           .wind = {.speed_m_s = 5.0 * fsw::kKnot,
                    .from_rad =
                        Runway31Axis().course_rad + 90.0 * fsw::kDegree}}),
      {.name = "takeoff",
       .description =
           "Takes off from Palo Alto runway 31 and climbs to 1000 ft",
       .start = TakeoffStart(),
       .duration_s = 120.0,
       .changes = {},
       .make_plan = &PaloAltoTakeoffPlan,
       .take_off = true},
  }};
  return kScenarios;
}

namespace {

constexpr int kStepsPerCycle =
    static_cast<int>(sim::kRateHz / fsw::kControlRateHz);
static_assert(
    kStepsPerCycle * fsw::kControlRateHz == sim::kRateHz,
    "the simulator rate must be a whole multiple of the control rate");

void ApplyChange(const TargetChange& change, fsw::Targets& targets) {
  if (change.altitude_m) {
    targets.altitude_m = *change.altitude_m;
  }
  if (change.heading_rad) {
    targets.heading_rad = *change.heading_rad;
  }
  if (change.calibrated_airspeed_m_s) {
    targets.calibrated_airspeed_m_s = *change.calibrated_airspeed_m_s;
  }
}

struct Observer {
  StateSource source = StateSource::kTruth;
  fsw::EstimatorConfig config{};
  sim::SensorModel sensor_model = sim::StartSensors(fsw::kDefaultSpecs, 0);
  fsw::EstimatorMemory estimator_memory = fsw::StartEstimator();
};

// Everything one flight carries from cycle to cycle. The landing and
// takeoff configs point at `plan`, so a Flight is never copied or moved.
struct Flight {
  sim::Plant* plant;
  fsw::AutopilotConfig config;
  fsw::AutopilotMemory memory;
  fsw::Targets targets;
  Observer observer;
  std::span<const TargetChange> pending;  // Changes not yet applied.
  fsw::ActuatorCommands last_commands;
  fsw::VehicleState truth;  // The plant's state now: read once per cycle.
  std::optional<fsw::FlightPlan> plan;  // Guidance, landing or takeoff.
  std::optional<fsw::GuidanceMemory> guidance;
  std::optional<fsw::LandingConfig> landing_config;
  std::optional<fsw::LandingMemory> landing;
  std::optional<fsw::TakeoffConfig> takeoff_config;
  std::optional<fsw::TakeoffMemory> takeoff;
  bool landed_extra_cycle = false;
};

fsw::ActuatorCommands ControlCycle(Flight& flight,
                                   const fsw::VehicleState& state) {
  if (flight.landing_config && flight.landing) {
    const fsw::LandingOutput landing =
        fsw::UpdateLanding(*flight.landing_config, state, *flight.landing);
    if (landing.on_ground) {
      return landing.ground_commands;
    }
    flight.targets = landing.targets;
    const fsw::ActuatorCommands commands = fsw::UpdateAutopilot(
        flight.config, flight.targets, state, flight.memory);
    flight.landing->throttle = commands.throttle;
    return commands;
  }
  if (flight.takeoff_config && flight.takeoff) {
    const fsw::LandingOutput takeoff =
        fsw::UpdateTakeoff(*flight.takeoff_config, state, *flight.takeoff);
    if (takeoff.on_ground) {
      return takeoff.ground_commands;
    }
    flight.targets = takeoff.targets;
    fsw::ActuatorCommands commands = fsw::UpdateAutopilot(
        flight.config, flight.targets, state, flight.memory);
    if (flight.takeoff->phase == fsw::TakeoffPhase::kRotate &&
        state.main_gear_on_ground) {
      const fsw::RunwayFrame runway_frame =
          fsw::RunwayFrameOf(flight.takeoff_config->runway, state);
      const double steer = fsw::CenterlineSteer(
          flight.takeoff_config->gains.centerline, runway_frame, state);
      commands.rudder = -steer;
    }
    return commands;
  }
  if (flight.guidance && flight.plan) {
    flight.targets = fsw::UpdateGuidance(fsw::kDefaultGuidance, *flight.plan,
                                         state, *flight.guidance);
  }
  return fsw::UpdateAutopilot(flight.config, flight.targets, state,
                              flight.memory);
}

fsw::SensorFrame Observe(Observer& observer, const sim::Plant& plant,
                         const fsw::VehicleState& truth) noexcept {
  if (observer.source == StateSource::kTruth) {
    return fsw::SensorFrame{};
  }
  return sim::SampleSensors(observer.config.specs, observer.sensor_model, truth,
                            plant.specific_force());
}

bool RunOneCycle(Flight& flight, double time_s,
                 const std::function<void(const CycleRecord&)>& record) {
  while (!flight.pending.empty() &&
         flight.pending.front().at_s <= time_s + 1e-9) {
    ApplyChange(flight.pending.front(), flight.targets);
    flight.pending = flight.pending.subspan(1);
  }

  const fsw::SensorFrame frame =
      Observe(flight.observer, *flight.plant, flight.truth);
  fsw::VehicleState flown = flight.truth;
  fsw::NavSnapshot snapshot{};
  bool estimate_valid = true;
  if (flight.observer.source == StateSource::kEstimate) {
    const fsw::Estimate estimate = fsw::UpdateEstimator(
        flight.observer.config, frame, &flight.observer.estimator_memory);
    estimate_valid = estimate.valid;
    flown = estimate.state;
    snapshot = estimate.nav;
  }

  fsw::ActuatorCommands commands{};
  if (flight.observer.source == StateSource::kEstimate && !estimate_valid) {
    commands = flight.last_commands;
  } else {
    commands = ControlCycle(flight, flown);
    flight.last_commands = commands;
  }

  for (int step = 0; step < kStepsPerCycle; ++step) {
    flight.plant->step(commands);
  }
  flight.truth = flight.plant->truth();
  record({.truth = flight.truth,
          .estimate = flown,
          .nav = snapshot,
          .targets = flight.targets,
          .commands = commands});

  if (flight.landing && flight.landing->phase == fsw::LandingPhase::kStopped) {
    if (flight.landed_extra_cycle) {
      return true;
    }
    flight.landed_extra_cycle = true;
  }
  return false;
}

void SettleGearOnGround(sim::Plant& plant) {
  const fsw::ActuatorCommands settle{};
  for (int step = 0; step < static_cast<int>(2.0 * sim::kRateHz); ++step) {
    plant.step(settle);
  }
}

fsw::FlightPlan RequireScenarioPlan(const Scenario& scenario) {
  if (scenario.make_plan == nullptr) {
    throw std::logic_error(
        std::format("scenario {} has no flight plan factory", scenario.name));
  }
  std::optional<fsw::FlightPlan> plan = scenario.make_plan();
  if (!plan) {
    throw std::logic_error(
        std::format("scenario {} has no valid flight plan", scenario.name));
  }
  return *plan;
}

}  // namespace

std::optional<fsw::FlightPlan> PaloAltoTakeoffPlan() noexcept {
  const RunwayAxis runway = Runway31Axis();
  const fsw::LocalPoint past_far{
      .north_m = (runway.length_m + 5000.0) * runway.u_hat.north_m,
      .east_m = (runway.length_m + 5000.0) * runway.u_hat.east_m};
  fsw::FlightPlan plan{};
  plan.origin = fsw::kPaloAlto31.threshold;
  plan.waypoints[0] = {
      .position = fsw::ToGeo(past_far, fsw::kPaloAlto31.threshold),
      .altitude_m = fsw::kPaloAlto31.elevation_m + 1000.0 * fsw::kFoot,
      .calibrated_airspeed_m_s = 74.0 * fsw::kKnot,
  };
  plan.count = 1;
  return plan;
}

std::optional<fsw::FlightPlan> PaloAltoAutolandPlan() noexcept {
  constexpr fsw::ApproachProfile kProfile{
      .initial_fix_distance_m = 8.0 * fsw::kNauticalMile,
      .initial_fix_altitude_m = 2000.0 * fsw::kFoot,
      .final_fix_distance_m = 4.0 * fsw::kNauticalMile,
      .final_fix_altitude_m = 1300.0 * fsw::kFoot,
      .airspeed_m_s = 80.0 * fsw::kKnot,
      .pass_altitude_m = 1000.0 * fsw::kFoot};
  std::optional<fsw::FlightPlan> plan =
      fsw::BuildApproach({}, fsw::kPaloAlto31, kProfile);
  if (!plan) {
    return plan;
  }
  // The scenario starts at the final approach fix, past the initial fix, so
  // the plan starts at the final approach fix too: guidance would otherwise
  // turn back to fly to the initial fix first.
  const std::span<fsw::Waypoint> active =
      std::span(plan->waypoints).first(plan->count);
  std::ranges::copy(std::views::drop(active, 1), active.begin());
  --plan->count;
  return plan;
}

std::optional<fsw::FlightPlan> PaloAltoApproach() noexcept {
  constexpr std::array<fsw::Waypoint, 1> kEnroute{{
      {.position = {.latitude_rad = 37.330 * fsw::kDegree,
                    .longitude_rad = -121.970 * fsw::kDegree},
       .altitude_m = 3000.0 * fsw::kFoot,
       .calibrated_airspeed_m_s = 100.0 * fsw::kKnot},
  }};
  constexpr fsw::ApproachProfile kProfile{
      .initial_fix_distance_m = 8.0 * fsw::kNauticalMile,
      .initial_fix_altitude_m = 2000.0 * fsw::kFoot,
      .final_fix_distance_m = 4.0 * fsw::kNauticalMile,
      .final_fix_altitude_m = 1300.0 * fsw::kFoot,
      .airspeed_m_s = 80.0 * fsw::kKnot,
      .pass_altitude_m = 1000.0 * fsw::kFoot};
  return fsw::BuildApproach(kEnroute, fsw::kPaloAlto31, kProfile);
}

const Scenario* FindScenario(const std::string_view name) noexcept {
  const std::array<Scenario, 12>& scenarios = Scenarios();
  const auto* const it = std::ranges::find(scenarios, name, &Scenario::name);
  return it == scenarios.end() ? nullptr : &*it;
}

void Fly(const Scenario& scenario, const std::filesystem::path& jsbsim_root,
         const sim::PlantOptions& plant_options,
         const SensorOptions& sensor_options,
         const std::function<void(const CycleRecord&)>& record) {
  const sim::InitialCondition& start = scenario.start;
  sim::Plant plant(jsbsim_root, start, plant_options);

  if (start.on_ground) {
    SettleGearOnGround(plant);
  }
  const fsw::VehicleState truth = plant.truth();
  const fsw::Trim trim{
      .commands = plant.trim_commands(),
      .pitch_rad = truth.pitch_rad,
      .calibrated_airspeed_m_s = truth.calibrated_airspeed_m_s};
  Flight flight{
      .plant = &plant,
      .config = {.gains = fsw::kDefaultGains, .trim = trim},
      .memory = fsw::Engage(trim),
      .targets = {.altitude_m = start.altitude_m,
                  .heading_rad = start.heading_rad,
                  .calibrated_airspeed_m_s = start.calibrated_airspeed_m_s},
      .observer = {.source =
                       sensor_options.source.value_or(scenario.state_source),
                   .config{.specs = fsw::kDefaultSpecs,
                           .terrain_elevation_m = start.terrain_elevation_m},
                   .sensor_model = sim::StartSensors(fsw::kDefaultSpecs,
                                                     sensor_options.seed)},
      .pending = scenario.changes,
      .last_commands = trim.commands,
      .truth = truth,
      .plan = std::nullopt,
      .guidance = std::nullopt,
      .landing_config = std::nullopt,
      .landing = std::nullopt,
      .takeoff_config = std::nullopt,
      .takeoff = std::nullopt};

  if (flight.observer.source == StateSource::kEstimate) {
    Observe(flight.observer, plant, truth);
  }
  record({.truth = truth,
          .estimate = truth,
          .nav = {},
          .targets = flight.targets,
          .commands = trim.commands});

  if (scenario.make_plan != nullptr && !scenario.land && !scenario.take_off) {
    flight.plan = RequireScenarioPlan(scenario);
    flight.guidance = fsw::StartPlan(*flight.plan, truth);
  }

  if (scenario.take_off) {
    flight.plan = RequireScenarioPlan(scenario);
    flight.takeoff_config = fsw::TakeoffConfig{.gains = fsw::kDefaultTakeoff,
                                               .runway = fsw::kPaloAlto31,
                                               .plan = &flight.plan.value()};
    flight.takeoff = fsw::StartTakeoff(*flight.takeoff_config, truth);
  }

  if (scenario.land) {
    flight.plan = RequireScenarioPlan(scenario);
    flight.landing_config = fsw::LandingConfig{.gains = fsw::kDefaultLanding,
                                               .runway = fsw::kPaloAlto31,
                                               .plan = &flight.plan.value()};
    flight.landing = fsw::StartLanding(*flight.landing_config, truth);
  }

  const std::int64_t cycles =
      std::llround(scenario.duration_s * fsw::kControlRateHz);

  for (std::int64_t cycle = 0; cycle < cycles; ++cycle) {
    const double t = static_cast<double>(cycle) / fsw::kControlRateHz;
    if (RunOneCycle(flight, t, record)) {
      break;
    }
  }
}

}  // namespace glidepath::app