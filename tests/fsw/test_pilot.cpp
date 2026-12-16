// Unit guardrail for the pilot: which mode's output reaches the controls.
#include "fsw/pilot.hpp"
#include "fsw/autopilot.hpp"
#include "fsw/guidance.hpp"
#include "fsw/landing.hpp"
#include "fsw/runway.hpp"
#include "fsw/takeoff.hpp"
#include "fsw/types.hpp"

#include "tests/fsw/runway_fixture.hpp"
#include "tests/support.hpp"

#include <catch2/catch_test_macros.hpp>

namespace glidepath::fsw {

namespace {

constexpr Trim kTrim{.commands = {.throttle = 0.7},
                     .pitch_rad = 0.0,
                     .calibrated_airspeed_m_s = 40.0};

VehicleState OnRunway(const double airspeed_m_s) {
  const Runway runway = TestRunway();
  return {.latitude_rad = runway.threshold.latitude_rad,
          .longitude_rad = runway.threshold.longitude_rad,
          .altitude_m = runway.elevation_m,
          .heading_rad = RunwayHeading(runway) + 0.05,
          .calibrated_airspeed_m_s = airspeed_m_s,
          .height_above_ground_m = kMainGearHeightM,
          .main_gear_on_ground = true,
          .nose_gear_on_ground = true};
}

Guidance RunwayGuidance(const VehicleState& state) {
  return StartPlan(StraightIn(RunwayAxis(TestRunway())), state);
}

}  // namespace

TEST_CASE("pilot: without a mode the autopilot flies the set targets") {
  const VehicleState state = OnRunway(40.0);
  const Targets targets{.altitude_m = 100.0, .calibrated_airspeed_m_s = 45.0};
  Pilot pilot{.autopilot = {.trim = kTrim}, .targets = targets};
  Autopilot alone{.trim = kTrim};
  const ActuatorCommands expected = alone.Update(targets, state);
  const ActuatorCommands out = pilot.Update(state);
  CHECK(out.elevator == expected.elevator);
  CHECK(out.throttle == expected.throttle);
  CHECK(pilot.targets.altitude_m == 100.0);
  CHECK(!pilot.done);
}

TEST_CASE("pilot: guidance replaces the targets") {
  const VehicleState state = OnRunway(40.0);
  Pilot pilot{.autopilot = {.trim = kTrim},
              .mode = RunwayGuidance(state),
              .targets = {.altitude_m = 100.0}};
  pilot.Update(state);
  CHECK(pilot.targets.lateral_mode == LateralMode::kBank);
  CHECK(pilot.targets.altitude_m != 100.0);
}

TEST_CASE("pilot: ground commands bypass the autopilot") {
  const VehicleState state = OnRunway(0.0);
  Pilot pilot{.autopilot = {.trim = kTrim},
              .mode = Landing{.runway = RunwayAxis(TestRunway()),
                              .guidance = RunwayGuidance(state),
                              .phase = LandingPhase::kStopped},
              .targets = {.altitude_m = 100.0}};
  const ActuatorCommands out = pilot.Update(state);
  CHECK(out.brakes == kLanding.brakes);
  CHECK(out.throttle == 0.0);
  CHECK(pilot.done);
  CHECK(pilot.targets.altitude_m == 100.0);
  CHECK(pilot.autopilot.last_commands.throttle == kTrim.commands.throttle);
}

TEST_CASE("pilot: the nosewheel keeps the rudder while rotating") {
  const VehicleState state = OnRunway(kTakeoff.rotate_airspeed_m_s);
  const RunwayAxis runway(TestRunway());
  Pilot pilot{
      .autopilot = {.trim = kTrim},
      .mode = Takeoff{.runway = runway, .guidance = RunwayGuidance(state)}};
  const ActuatorCommands out = pilot.Update(state);
  CHECK(out.rudder == -CenterlineSteer(runway, state));
  CHECK(out.rudder != pilot.autopilot.last_commands.rudder);
  CHECK(out.throttle == 1.0);
}

}  // namespace glidepath::fsw
