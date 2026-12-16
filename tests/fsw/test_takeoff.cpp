// Unit guardrail for takeoff as a pure function: each decision-table row is
// checked with oracle formulas computed in the test.
#include "fsw/geodesy.hpp"
#include "fsw/guidance.hpp"
#include "fsw/landing.hpp"
#include "fsw/runway.hpp"
#include "fsw/takeoff.hpp"
#include "fsw/types.hpp"

#include "tests/allocation_counter.hpp"
#include "tests/fsw/runway_fixture.hpp"
#include "tests/support.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

namespace glidepath::fsw {

namespace {

FlightPlan StraightPlan(const Runway& runway) {
  const LocalFrame frame(runway.threshold);
  return {.frame = frame,
          .waypoints = {
              {.position = frame.ToLocal(runway.far_end),
               .altitude_m = runway.elevation_m + kTakeoff.target_height_m,
               .calibrated_airspeed_m_s = kTakeoff.climb_airspeed_m_s}}};
}

VehicleState StateOnRunway(const Runway& runway, double airspeed,
                           double height_agl, bool main_wow, double pitch) {
  return VehicleState{
      .time_s = 5.0,
      .latitude_rad = runway.threshold.latitude_rad,
      .longitude_rad = runway.threshold.longitude_rad,
      .altitude_m = runway.elevation_m + height_agl,
      .roll_rad = 0.0,
      .pitch_rad = pitch,
      .heading_rad = RunwayHeading(runway),
      .roll_rate_rad_s = 0.0,
      .pitch_rate_rad_s = 0.0,
      .yaw_rate_rad_s = 0.0,
      .calibrated_airspeed_m_s = airspeed,
      .climb_rate_m_s = 0.0,
      .north_velocity_m_s = airspeed,
      .east_velocity_m_s = 0.0,
      .height_above_ground_m = height_agl,
      .main_gear_on_ground = main_wow,
      .nose_gear_on_ground = main_wow,
  };
}

Takeoff StartTakeoff(const Runway& runway, const VehicleState& state,
                     TakeoffPhase phase = TakeoffPhase::kRoll) {
  return {.runway = RunwayAxis(runway),
          .guidance = StartPlan(StraightPlan(runway), state),
          .phase = phase};
}

}  // namespace

TEST_CASE("UpdateTakeoff allocates nothing") {
  const Runway runway = TestRunway();
  const VehicleState state =
      StateOnRunway(runway, 20.0 * test::kKnot, 1.5, true, 0.0);
  Takeoff takeoff = StartTakeoff(runway, state);
  const std::size_t before = test::AllocationCount();
  for (int i = 0; i < 100; ++i) {
    (void)takeoff.Update(state);
  }
  CHECK(test::AllocationCount() == before);
}

TEST_CASE("kRoll stays on the ground below rotation speed") {
  const Runway runway = TestRunway();
  const VehicleState state = StateOnRunway(
      runway, kTakeoff.rotate_airspeed_m_s - 5.0, 1.32, true, 0.0);
  Takeoff takeoff = StartTakeoff(runway, state);
  const Step out = takeoff.Update(state);
  REQUIRE(takeoff.phase == TakeoffPhase::kRoll);
  REQUIRE(out.ground);
  CHECK(out.ground->throttle == 1.0);
  CHECK(out.ground->flaps == 0.0);
  CHECK(out.ground->elevator == 0.0);
}

TEST_CASE("kRoll enters rotate at rotation speed") {
  const Runway runway = TestRunway();
  const VehicleState state =
      StateOnRunway(runway, kTakeoff.rotate_airspeed_m_s, 1.32, true, 0.0);
  Takeoff takeoff = StartTakeoff(runway, state);
  const Step out = takeoff.Update(state);
  REQUIRE(takeoff.phase == TakeoffPhase::kRotate);
  CHECK(!out.ground);
  CHECK(out.rudder);  // The nosewheel still steers.
  CHECK(out.targets.min_pitch_rad == kTakeoff.rotate_pitch_rad);
  CHECK(out.targets.vertical_mode == VerticalMode::kClimbRate);
  CHECK(out.targets.climb_rate_m_s == 0.0);
  CHECK(out.targets.throttle_mode == ThrottleMode::kDirect);
  CHECK(out.targets.throttle == 1.0);
}

TEST_CASE("kRotate enters climb after liftoff") {
  const Runway runway = TestRunway();
  const double h_agl = kTakeoff.liftoff_height_m + kMainGearHeightM + 1.0;
  const VehicleState state = StateOnRunway(runway, 40.0 * test::kKnot, h_agl,
                                           false, 5.0 * test::kDegree);
  Takeoff takeoff = StartTakeoff(runway, state, TakeoffPhase::kRotate);
  const Step out = takeoff.Update(state);
  REQUIRE(takeoff.phase == TakeoffPhase::kClimb);
  CHECK(!out.ground);
  const double height_cmd =
      kTakeoff.climb_height_gain * (kTakeoff.target_height_m - h_agl);
  const double expected_climb =
      std::min(kTakeoff.climb_rate_m_s, height_cmd) +
      kTakeoff.climb_airspeed_gain *
          (state.calibrated_airspeed_m_s - kTakeoff.climb_airspeed_m_s);
  CHECK(out.targets.climb_rate_m_s ==
        Catch::Approx(expected_climb).margin(1e-9));
  CHECK(out.targets.throttle == 1.0);
}

TEST_CASE("kClimb finishes at target height") {
  const Runway runway = TestRunway();
  const VehicleState state =
      StateOnRunway(runway, kTakeoff.climb_airspeed_m_s,
                    kTakeoff.target_height_m, false, 5.0 * test::kDegree);
  Takeoff takeoff = StartTakeoff(runway, state, TakeoffPhase::kClimb);
  const Step out = takeoff.Update(state);
  REQUIRE(takeoff.phase == TakeoffPhase::kDone);
  CHECK(out.targets.vertical_mode == VerticalMode::kAltitude);
  CHECK(out.targets.altitude_m ==
        Catch::Approx(runway.elevation_m + kTakeoff.target_height_m)
            .margin(1e-6));
  CHECK(out.targets.calibrated_airspeed_m_s == kTakeoff.climb_airspeed_m_s);
}

TEST_CASE("kDone holds altitude and vy") {
  const Runway runway = TestRunway();
  const VehicleState state =
      StateOnRunway(runway, kTakeoff.climb_airspeed_m_s,
                    kTakeoff.target_height_m, false, 3.0 * test::kDegree);
  Takeoff takeoff = StartTakeoff(runway, state, TakeoffPhase::kDone);
  const Step out = takeoff.Update(state);
  CHECK(takeoff.phase == TakeoffPhase::kDone);
  CHECK(out.targets.vertical_mode == VerticalMode::kAltitude);
  CHECK(out.targets.throttle_mode == ThrottleMode::kAirspeed);
}

}  // namespace glidepath::fsw