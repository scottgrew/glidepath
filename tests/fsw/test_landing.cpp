// Unit guardrail for landing as a pure function: each decision-table row is
// checked with oracle formulas computed in the test, not from the code.
#include "fsw/geodesy.hpp"
#include "fsw/guidance.hpp"
#include "fsw/landing.hpp"
#include "fsw/runway.hpp"
#include "fsw/types.hpp"

#include "tests/allocation_counter.hpp"
#include "tests/fsw/runway_fixture.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <numbers>

namespace glidepath::fsw {

namespace {

constexpr double kThrottle = 0.8;  // The last throttle command.

FlightPlan StraightPlan(const Runway& runway) {
  return {.frame = LocalFrame(runway.threshold),
          .waypoints = {{.position = -5000.0 * RunwayDirection(runway),
                         .altitude_m = 400.0,
                         .calibrated_airspeed_m_s = 40.0}}};
}

VehicleState StateOnRunway(const Runway& runway, double along_m, double cross_m,
                           double heading_rad, double ground_speed,
                           double height_agl, bool main_wow, bool nose_wow,
                           double climb_rate) {
  const GeoPoint geo = RunwayPointAt(runway, along_m, cross_m);
  return VehicleState{
      .time_s = 10.0,
      .latitude_rad = geo.latitude_rad,
      .longitude_rad = geo.longitude_rad,
      .altitude_m = runway.elevation_m + height_agl,
      .roll_rad = 0.0,
      .pitch_rad = 0.0,
      .heading_rad = heading_rad,
      .roll_rate_rad_s = 0.0,
      .pitch_rate_rad_s = 0.0,
      .yaw_rate_rad_s = 0.1,
      .calibrated_airspeed_m_s = ground_speed,
      .climb_rate_m_s = climb_rate,
      .north_velocity_m_s = ground_speed * std::cos(heading_rad),
      .east_velocity_m_s = ground_speed * std::sin(heading_rad),
      .height_above_ground_m = height_agl,
      .main_gear_on_ground = main_wow,
      .nose_gear_on_ground = nose_wow,
  };
}

Landing StartLanding(const Runway& runway, const VehicleState& state) {
  return {.runway = RunwayAxis(runway),
          .guidance = StartPlan(StraightPlan(runway), state)};
}

Landing LandingAt(const Runway& runway, const VehicleState& state,
                  LandingPhase phase) {
  Landing landing = StartLanding(runway, state);
  landing.phase = phase;
  return landing;
}

}  // namespace

TEST_CASE("UpdateLanding allocates nothing") {
  const Runway runway = TestRunway();
  const VehicleState state =
      StateOnRunway(runway, -3000.0, 0.0, RunwayHeading(runway), 40.0, 200.0,
                    false, false, -2.0);
  Landing landing = StartLanding(runway, state);
  const std::size_t before = test::AllocationCount();
  for (int i = 0; i < 100; ++i) {
    (void)landing.Update(state, kThrottle);
  }
  CHECK(test::AllocationCount() == before);
}

TEST_CASE("kApproach stays in approach above the flare height") {
  const Runway runway = TestRunway();
  const double h_agl = kLanding.flare_height_m + kMainGearHeightM + 5.0;
  const VehicleState state =
      StateOnRunway(runway, -2000.0, 0.0, RunwayHeading(runway), 35.0, h_agl,
                    false, false, -3.0);
  Landing landing = StartLanding(runway, state);
  const Step out = landing.Update(state, kThrottle);
  REQUIRE(landing.phase == LandingPhase::kApproach);
  const double tan_gs = std::tan(kLanding.glideslope_rad);
  const double along = -2000.0;
  const double h_gs = tan_gs * (kLanding.aim_point_m - along);
  const double expected_climb =
      -35.0 * tan_gs + kLanding.glideslope_gain * (h_gs - h_agl);
  CHECK(out.targets.vertical_mode == VerticalMode::kClimbRate);
  CHECK(std::abs(out.targets.climb_rate_m_s - expected_climb) < 1e-9);
  CHECK(out.targets.calibrated_airspeed_m_s == kLanding.approach_airspeed_m_s);
  CHECK(out.targets.flaps == 1.0);
  CHECK(!out.ground);
}

TEST_CASE("kApproach enters flare below the flare height") {
  const Runway runway = TestRunway();
  const double h_main = kLanding.flare_height_m - 1.0;
  const double h_agl = h_main + kMainGearHeightM;
  const VehicleState state =
      StateOnRunway(runway, 100.0, 0.0, RunwayHeading(runway), 30.0, h_agl,
                    false, false, -2.5);
  Landing landing = StartLanding(runway, state);
  const Step out = landing.Update(state, kThrottle);
  REQUIRE(landing.phase == LandingPhase::kFlare);
  const double denom =
      std::max(-state.climb_rate_m_s - kLanding.touchdown_sink_m_s, 0.2);
  CHECK(std::abs(landing.flare_time_constant_s - h_main / denom) < 1e-9);
  const double expected_climb =
      -(std::max(h_main, 0.0) / landing.flare_time_constant_s +
        kLanding.touchdown_sink_m_s);
  CHECK(out.targets.vertical_mode == VerticalMode::kClimbRate);
  CHECK(std::abs(out.targets.climb_rate_m_s - expected_climb) < 1e-9);
  CHECK(out.targets.lateral_mode == LateralMode::kBank);
  CHECK(out.targets.yaw_mode == YawMode::kHeading);
  CHECK(out.targets.yaw_heading_rad ==
        Catch::Approx(RunwayHeading(runway)).margin(1e-9));
  CHECK(out.targets.throttle_mode == ThrottleMode::kDirect);
  CHECK(out.targets.flaps == 1.0);
}

TEST_CASE("kFlare moves to rollout when the mains touch") {
  const Runway runway = TestRunway();
  const VehicleState state = StateOnRunway(
      runway, 200.0, 0.0, RunwayHeading(runway), 25.0, 3.0, true, false, -0.5);
  Landing landing = LandingAt(runway, state, LandingPhase::kFlare);
  landing.flare_time_constant_s = 2.0;
  const Step out = landing.Update(state, kThrottle);
  REQUIRE(landing.phase == LandingPhase::kRollout);
  REQUIRE(out.ground);
}

TEST_CASE("kFlare holds flare targets in the air") {
  const Runway runway = TestRunway();
  const double h_main = 4.0;
  const VehicleState state =
      StateOnRunway(runway, 150.0, 0.0, RunwayHeading(runway), 28.0,
                    h_main + kMainGearHeightM, false, false, -1.0);
  Landing landing = LandingAt(runway, state, LandingPhase::kFlare);
  landing.flare_time_constant_s = 3.0;
  const Step out = landing.Update(state, kThrottle);
  REQUIRE(landing.phase == LandingPhase::kFlare);
  const double expected_climb =
      -(h_main / landing.flare_time_constant_s + kLanding.touchdown_sink_m_s);
  CHECK(std::abs(out.targets.climb_rate_m_s - expected_climb) < 1e-9);
  const double expected_throttle =
      std::max(0.0, kThrottle - 1.0 / kControlRateHz / kLanding.idle_ramp_s);
  CHECK(std::abs(out.targets.throttle - expected_throttle) < 1e-12);
}

TEST_CASE("kRollout commands steering from the oracle formula") {
  const Runway runway = TestRunway();
  const double heading = RunwayHeading(runway) + 0.05;
  const VehicleState state =
      StateOnRunway(runway, 250.0, 0.0, heading, 5.0, 0.5, true, false, 0.0);
  Landing landing = LandingAt(runway, state, LandingPhase::kRollout);
  const Step out = landing.Update(state, kThrottle);
  const double heading_err =
      std::remainder(heading - RunwayHeading(runway), 2.0 * std::numbers::pi);
  const double steer =
      std::clamp(-(kCenterline.heading * heading_err +
                   kCenterline.yaw_rate * state.yaw_rate_rad_s),
                 -1.0, 1.0);
  REQUIRE(out.ground);
  CHECK(out.ground->rudder == Catch::Approx(-steer).margin(1e-9));
  CHECK(out.ground->brakes == 0.0);
}

TEST_CASE("kRollout stops with brakes once the nose is down and slow") {
  const Runway runway = TestRunway();
  const VehicleState state =
      StateOnRunway(runway, 300.0, 0.0, RunwayHeading(runway),
                    kLanding.stopped_speed_m_s - 0.1, 0.0, true, true, 0.0);
  Landing landing = LandingAt(runway, state, LandingPhase::kRollout);
  (void)landing.Update(state, kThrottle);
  REQUIRE(landing.phase == LandingPhase::kStopped);
}

TEST_CASE("flare pitch floor rises from entry pitch to flare pitch") {
  const Runway runway = TestRunway();
  const double entry_h = kLanding.flare_height_m - 2.0;
  const double entry_pitch = 2.0 * test::kDegree;
  VehicleState at_entry =
      StateOnRunway(runway, 120.0, 0.0, RunwayHeading(runway), 28.0,
                    entry_h + kMainGearHeightM, false, false, -1.0);
  at_entry.pitch_rad = entry_pitch;
  Landing landing = LandingAt(runway, at_entry, LandingPhase::kFlare);
  landing.flare_time_constant_s = 4.0;
  landing.flare_entry_height_m = entry_h;
  landing.flare_entry_pitch_rad = entry_pitch;
  const Step out_entry = landing.Update(at_entry, kThrottle);
  CHECK(out_entry.targets.min_pitch_rad ==
        Catch::Approx(entry_pitch).margin(1e-9));

  const double half_h = entry_h / 2.0;
  const double expected_mid =
      entry_pitch + 0.5 * (kLanding.flare_pitch_rad - entry_pitch);
  VehicleState halfway = at_entry;
  halfway.height_above_ground_m = half_h + kMainGearHeightM;
  const Step out_half = landing.Update(halfway, kThrottle);
  CHECK(out_half.targets.min_pitch_rad ==
        Catch::Approx(expected_mid).margin(1e-9));

  VehicleState at_runway = at_entry;
  at_runway.height_above_ground_m = kMainGearHeightM;
  const Step out_zero = landing.Update(at_runway, kThrottle);
  CHECK(out_zero.targets.min_pitch_rad ==
        Catch::Approx(kLanding.flare_pitch_rad).margin(1e-9));
}

TEST_CASE("rollout cross-track sign: right of centerline steers left") {
  const Runway runway = TestRunway();
  const double heading = RunwayHeading(runway);
  const VehicleState state =
      StateOnRunway(runway, 200.0, 5.0, heading, 8.0, 0.5, true, false, 0.0);
  Landing landing = LandingAt(runway, state, LandingPhase::kRollout);
  const Step out = landing.Update(state, kThrottle);
  const Eigen::Vector2d aircraft =
      LocalFrame(runway.threshold).ToLocal(PositionOf(state));
  const Eigen::Vector2d u = RunwayDirection(runway);
  const double cross_m = u.x() * aircraft.y() - u.y() * aircraft.x();
  CHECK(cross_m == Catch::Approx(5.0).margin(0.05));
  const double steer = std::clamp(
      -(kCenterline.cross * cross_m +
        kCenterline.heading *
            std::remainder(heading - heading, 2.0 * std::numbers::pi) +
        kCenterline.yaw_rate * state.yaw_rate_rad_s),
      -1.0, 1.0);
  (void)steer;
  CHECK(steer < 0.0);
  CHECK(out.ground->rudder == Catch::Approx(-steer).margin(1e-9));
}

TEST_CASE("decrab bank sign below start_height_m on approach") {
  const Runway runway = TestRunway();
  const double heading = RunwayHeading(runway);
  const double h_main = kLanding.decrab.start_height_m - 5.0;
  const double h_agl = h_main + kMainGearHeightM;
  const Eigen::Vector2d un = RunwayDirection(runway);

  VehicleState drift_right = StateOnRunway(runway, -500.0, 0.0, heading, 40.0,
                                           h_agl, false, false, -2.0);
  drift_right.north_velocity_m_s = un.x();
  drift_right.east_velocity_m_s = un.y() + 1.0;
  Landing landing = StartLanding(runway, drift_right);
  const Step out_drift = landing.Update(drift_right, kThrottle);
  CHECK(out_drift.targets.bank_rad < 0.0);

  VehicleState right_of = StateOnRunway(runway, -500.0, 2.0, heading, 40.0,
                                        h_agl, false, false, -2.0);
  landing = StartLanding(runway, right_of);
  const Step out_cross = landing.Update(right_of, kThrottle);
  CHECK(out_cross.targets.bank_rad < 0.0);

  VehicleState left_drift = StateOnRunway(runway, -500.0, -3.0, heading, 40.0,
                                          h_agl, false, false, -2.0);
  left_drift.north_velocity_m_s = un.x();
  left_drift.east_velocity_m_s = un.y() - 1.0;
  landing = StartLanding(runway, left_drift);
  const Step out_left = landing.Update(left_drift, kThrottle);
  CHECK(out_left.targets.bank_rad > 0.0);
}

TEST_CASE("decrab bank is clamped at ten degrees") {
  const Runway runway = TestRunway();
  const double h_agl =
      (kLanding.decrab.start_height_m - 1.0) + kMainGearHeightM;
  const VehicleState state =
      StateOnRunway(runway, -400.0, 50.0, RunwayHeading(runway), 40.0, h_agl,
                    false, false, -2.0);
  Landing landing = StartLanding(runway, state);
  const Step out = landing.Update(state, kThrottle);
  CHECK(std::abs(out.targets.bank_rad) <= 10.0 * test::kDegree + 1e-12);
}

TEST_CASE("yaw_mode is kHeading below start_height_m and coordinated above") {
  const Runway runway = TestRunway();
  const double heading = RunwayHeading(runway);
  const double low_agl =
      (kLanding.decrab.start_height_m - 10.0) + kMainGearHeightM;
  VehicleState low = StateOnRunway(runway, -800.0, 0.0, heading, 40.0, low_agl,
                                   false, false, -3.0);
  Landing landing = StartLanding(runway, low);
  const Step out_low = landing.Update(low, kThrottle);
  CHECK(out_low.targets.yaw_mode == YawMode::kHeading);
  CHECK(out_low.targets.yaw_heading_rad == Catch::Approx(heading).margin(1e-9));

  const double high_agl =
      (kLanding.decrab.start_height_m + 20.0) + kMainGearHeightM;
  VehicleState high = StateOnRunway(runway, -2000.0, 0.0, heading, 40.0,
                                    high_agl, false, false, -3.0);
  landing = StartLanding(runway, high);
  const Step out_high = landing.Update(high, kThrottle);
  CHECK(out_high.targets.yaw_mode == YawMode::kCoordinated);
}

TEST_CASE("kStopped holds rollout commands with brakes") {
  const Runway runway = TestRunway();
  const VehicleState state = StateOnRunway(
      runway, 320.0, 0.0, RunwayHeading(runway), 0.0, 0.0, true, true, 0.0);
  Landing landing = LandingAt(runway, state, LandingPhase::kStopped);
  const Step out = landing.Update(state, kThrottle);
  CHECK(landing.phase == LandingPhase::kStopped);
  CHECK(out.ground->brakes == kLanding.brakes);
}

}  // namespace glidepath::fsw