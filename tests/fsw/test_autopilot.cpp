// Unit guardrail for the autopilot as a pure function: no simulator. Each case
// feeds one hand-built state and checks the direction, limit or memory rule
// the design fixes for M1.
#include "fsw/autopilot.hpp"
#include "fsw/types.hpp"

#include "tests/support.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace glidepath::fsw {

namespace {

constexpr double kSurfaceStep = 1.0 / kControlRateHz;  // 1 per second.

// Trim measured for the c172p at 4000 ft, 100 kt, heading east.
constexpr Trim kTrim{.commands = {.elevator = 0.0,
                                  .aileron = 0.0331,
                                  .rudder = -0.0038,
                                  .throttle = 0.7204,
                                  .flaps = 0.0,
                                  .brakes = 0.0},
                     .pitch_rad = 0.392 * test::kDegree,
                     .calibrated_airspeed_m_s = 51.4444};

// Level flight exactly on every target, at rest in every rate.
constexpr VehicleState kLevel{.time_s = 0.0,
                              .latitude_rad = 0.0,
                              .longitude_rad = 0.0,
                              .altitude_m = 1219.2,
                              .roll_rad = 0.0,
                              .pitch_rad = 0.392 * test::kDegree,
                              .heading_rad = 90.0 * test::kDegree,
                              .roll_rate_rad_s = 0.0,
                              .pitch_rate_rad_s = 0.0,
                              .yaw_rate_rad_s = 0.0,
                              .calibrated_airspeed_m_s = 51.4444,
                              .climb_rate_m_s = 0.0};
constexpr Targets kOnTarget{.altitude_m = 1219.2,
                            .heading_rad = 90.0 * test::kDegree,
                            .calibrated_airspeed_m_s = 51.4444};

}  // namespace

TEST_CASE("on target at trim the autopilot returns the trim commands") {
  Autopilot autopilot{.trim = kTrim};
  const ActuatorCommands out = autopilot.Update(kOnTarget, kLevel);
  CHECK(std::abs(out.elevator - kTrim.commands.elevator) < 1e-12);
  CHECK(std::abs(out.aileron - kTrim.commands.aileron) < 1e-12);
  CHECK(std::abs(out.rudder - kTrim.commands.rudder) < 1e-12);
  CHECK(std::abs(out.throttle - kTrim.commands.throttle) < 1e-12);
}

TEST_CASE("each loop pushes the right surface the right way") {
  SECTION("below the target altitude the elevator raises the nose") {
    Targets targets = kOnTarget;
    targets.altitude_m += 100.0;
    // The climb-rate command slews at 1 m/s^2, so give it 2 s to build.
    Autopilot autopilot{.trim = kTrim};
    ActuatorCommands out{};
    for (int i = 0; i < 80; ++i) {
      out = autopilot.Update(targets, kLevel);
    }
    CHECK(out.elevator < kTrim.commands.elevator - 0.01);
  }
  SECTION("too slow opens the throttle") {
    Targets targets = kOnTarget;
    targets.calibrated_airspeed_m_s += 5.0;
    Autopilot autopilot{.trim = kTrim};
    CHECK(autopilot.Update(targets, kLevel).throttle > kTrim.commands.throttle);
  }
  SECTION("a heading to the right rolls right") {
    Targets targets = kOnTarget;
    targets.heading_rad = 120.0 * test::kDegree;
    Autopilot autopilot{.trim = kTrim};
    ActuatorCommands out{};
    for (int i = 0; i < 40; ++i) {
      out = autopilot.Update(targets, kLevel);
    }
    CHECK(out.aileron > kTrim.commands.aileron + 0.01);
  }
}

TEST_CASE("a coordinated turn needs no rudder correction") {
  // Yaw rate exactly g tan(bank) / V is a coordinated turn: the yaw damper
  // must leave the rudder at trim. A wrong sign doubles the error instead.
  VehicleState state = kLevel;
  state.roll_rad = 20.0 * test::kDegree;
  state.yaw_rate_rad_s =
      9.80665 * std::tan(state.roll_rad) / state.calibrated_airspeed_m_s;
  Autopilot autopilot{.trim = kTrim};
  const ActuatorCommands out = autopilot.Update(kOnTarget, state);
  CHECK(std::abs(out.rudder - kTrim.commands.rudder) < 1e-9);
}

TEST_CASE("heading error wraps through north the short way") {
  // Heading 350 to target 010 is 20 deg right, not 340 deg left.
  VehicleState state = kLevel;
  state.heading_rad = 350.0 * test::kDegree;
  Targets targets = kOnTarget;
  targets.heading_rad = 10.0 * test::kDegree;
  Autopilot autopilot{.trim = kTrim};
  for (int i = 0; i < 40; ++i) autopilot.Update(targets, state);
  CHECK(autopilot.bank_command_rad > 0.0);
}

TEST_CASE("bank command is capped at 25 deg and slews at 5 deg/s") {
  Targets targets = kOnTarget;
  targets.heading_rad = 270.0 * test::kDegree;  // 180 deg away.
  Autopilot autopilot{.trim = kTrim};
  autopilot.Update(targets, kLevel);
  CHECK(std::abs(autopilot.bank_command_rad) <=
        5.0 * test::kDegree / kControlRateHz + 1e-12);
  for (int i = 0; i < 400; ++i) autopilot.Update(targets, kLevel);
  CHECK(std::abs(autopilot.bank_command_rad) <= 25.0 * test::kDegree + 1e-12);
  CHECK(std::abs(autopilot.bank_command_rad) >= 25.0 * test::kDegree - 1e-9);
}

TEST_CASE("no surface moves more than 1 per second") {
  // A large error on every axis at once.
  const Targets targets{.altitude_m = 5000.0,
                        .heading_rad = 0.0,
                        .calibrated_airspeed_m_s = 20.0};
  VehicleState state = kLevel;
  state.pitch_rate_rad_s = 1.0;
  state.roll_rate_rad_s = -1.0;
  state.yaw_rate_rad_s = 1.0;
  Autopilot autopilot{.trim = kTrim};
  ActuatorCommands previous = kTrim.commands;
  for (int i = 0; i < 200; ++i) {
    const ActuatorCommands out = autopilot.Update(targets, state);
    CHECK(std::abs(out.elevator - previous.elevator) <= kSurfaceStep + 1e-12);
    CHECK(std::abs(out.aileron - previous.aileron) <= kSurfaceStep + 1e-12);
    CHECK(std::abs(out.rudder - previous.rudder) <= kSurfaceStep + 1e-12);
    CHECK(out.throttle >= 0.0);
    CHECK(out.throttle <= 1.0);
    previous = out;
  }
}

TEST_CASE("a non-finite state holds the previous commands") {
  Targets targets = kOnTarget;
  targets.altitude_m += 100.0;
  Autopilot autopilot{.trim = kTrim};
  for (int i = 0; i < 40; ++i) autopilot.Update(targets, kLevel);
  const ActuatorCommands before = autopilot.last_commands;
  VehicleState bad = kLevel;
  bad.pitch_rad = std::numeric_limits<double>::quiet_NaN();
  const ActuatorCommands out = autopilot.Update(targets, bad);
  CHECK(out.elevator == before.elevator);
  CHECK(out.aileron == before.aileron);
  CHECK(out.rudder == before.rudder);
  CHECK(out.throttle == before.throttle);
  CHECK(autopilot.held_on_bad_input);
}

TEST_CASE("kClimbRate tracks a commanded climb rate with slew") {
  Targets targets = kOnTarget;
  targets.vertical_mode = VerticalMode::kClimbRate;
  targets.climb_rate_m_s = 2.0;
  Autopilot autopilot{.trim = kTrim};
  const double dt = 1.0 / kControlRateHz;
  const double slew = kGains.climb_rate_slew_m_s2 * dt;
  double expected = 0.0;
  for (int i = 0; i < 200; ++i) {
    autopilot.Update(targets, kLevel);
    expected = std::clamp(2.0, expected - slew, expected + slew);
    CHECK(std::abs(autopilot.climb_rate_command_m_s - expected) < 1e-12);
  }
}

TEST_CASE("kDirect passes throttle through clamped") {
  Targets targets = kOnTarget;
  targets.throttle_mode = ThrottleMode::kDirect;
  targets.throttle = 1.5;
  Autopilot autopilot{.trim = kTrim};
  const ActuatorCommands out = autopilot.Update(targets, kLevel);
  CHECK(out.throttle == 1.0);
  targets.throttle = -0.1;
  CHECK(autopilot.Update(targets, kLevel).throttle == 0.0);
  targets.throttle = 0.42;
  CHECK(std::abs(autopilot.Update(targets, kLevel).throttle - 0.42) < 1e-12);
}

TEST_CASE("pitch loop gain scales with dynamic pressure") {
  Targets targets = kOnTarget;
  targets.vertical_mode = VerticalMode::kClimbRate;
  targets.climb_rate_m_s = 2.0;
  VehicleState state = kLevel;
  state.pitch_rate_rad_s = 0.0;
  Autopilot autopilot{.trim = kTrim};
  const ActuatorCommands at_trim = autopilot.Update(targets, state);
  const double offset_trim = at_trim.elevator - kTrim.commands.elevator;

  autopilot = {.trim = kTrim};
  state.calibrated_airspeed_m_s = kTrim.calibrated_airspeed_m_s / 2.0;
  const ActuatorCommands at_half = autopilot.Update(targets, state);
  const double offset_half = at_half.elevator - kTrim.commands.elevator;
  CHECK(std::abs(offset_half) ==
        Catch::Approx(4.0 * std::abs(offset_trim)).margin(1e-9));

  autopilot = {.trim = kTrim};
  state.calibrated_airspeed_m_s = kTrim.calibrated_airspeed_m_s / 3.0;
  const ActuatorCommands at_third = autopilot.Update(targets, state);
  const double offset_third = at_third.elevator - kTrim.commands.elevator;
  CHECK(std::abs(offset_third) ==
        Catch::Approx(4.0 * std::abs(offset_trim)).margin(1e-9));
  CHECK(std::abs(offset_third) ==
        Catch::Approx(std::abs(offset_half)).margin(1e-9));
}

TEST_CASE("min_pitch_rad enforces a pitch command floor") {
  Targets targets = kOnTarget;
  targets.vertical_mode = VerticalMode::kClimbRate;
  targets.climb_rate_m_s = -4.0;
  VehicleState state = kLevel;
  Autopilot autopilot{.trim = kTrim};
  const ActuatorCommands baseline = autopilot.Update(targets, state);
  targets.min_pitch_rad = kTrim.pitch_rad - 10.0 * test::kDegree;
  autopilot = {.trim = kTrim};
  const ActuatorCommands below_floor = autopilot.Update(targets, state);
  CHECK(below_floor.elevator == Catch::Approx(baseline.elevator).margin(1e-12));
  targets.min_pitch_rad = kTrim.pitch_rad + 5.0 * test::kDegree;
  autopilot = {.trim = kTrim};
  const ActuatorCommands above_floor = autopilot.Update(targets, state);
  CHECK(above_floor.elevator < baseline.elevator);
}

TEST_CASE("heading rudder sign holds the nose on yaw_heading_rad") {
  Targets targets = kOnTarget;
  targets.yaw_mode = YawMode::kHeading;
  targets.yaw_heading_rad = 90.0 * test::kDegree;
  VehicleState state = kLevel;
  state.yaw_rate_rad_s = 0.0;
  Autopilot autopilot{.trim = kTrim};

  state.heading_rad = 92.0 * test::kDegree;
  const double right = autopilot.Update(targets, state).rudder;
  CHECK(right > kTrim.commands.rudder);

  state.heading_rad = 88.0 * test::kDegree;
  autopilot = {.trim = kTrim};
  const double left = autopilot.Update(targets, state).rudder;
  CHECK(left < kTrim.commands.rudder);

  state.heading_rad = 90.0 * test::kDegree;
  autopilot = {.trim = kTrim};
  const double on = autopilot.Update(targets, state).rudder;
  CHECK(std::abs(on - kTrim.commands.rudder) < 1e-9);
}

TEST_CASE("roll loop gain scales with dynamic pressure only in de-crab") {
  Targets targets = kOnTarget;
  targets.lateral_mode = LateralMode::kBank;
  targets.bank_rad = 10.0 * test::kDegree;
  VehicleState state = kLevel;
  state.roll_rate_rad_s = 0.0;

  SECTION("kHeading at half trim airspeed the aileron correction is 4x trim") {
    targets.yaw_mode = YawMode::kHeading;
    Autopilot autopilot{.trim = kTrim};
    const ActuatorCommands at_trim = autopilot.Update(targets, state);
    const double offset_trim = at_trim.aileron - kTrim.commands.aileron;

    autopilot = {.trim = kTrim};
    state.calibrated_airspeed_m_s = kTrim.calibrated_airspeed_m_s / 2.0;
    const ActuatorCommands at_half = autopilot.Update(targets, state);
    const double offset_half = at_half.aileron - kTrim.commands.aileron;
    CHECK(std::abs(offset_half) ==
          Catch::Approx(4.0 * std::abs(offset_trim)).margin(1e-9));
  }

  SECTION("kCoordinated at half trim airspeed equals trim") {
    targets.yaw_mode = YawMode::kCoordinated;
    state.calibrated_airspeed_m_s = kTrim.calibrated_airspeed_m_s;
    Autopilot autopilot{.trim = kTrim};
    const ActuatorCommands at_trim = autopilot.Update(targets, state);
    const double offset_trim = at_trim.aileron - kTrim.commands.aileron;

    autopilot = {.trim = kTrim};
    state.calibrated_airspeed_m_s = kTrim.calibrated_airspeed_m_s / 2.0;
    const ActuatorCommands at_half = autopilot.Update(targets, state);
    const double offset_half = at_half.aileron - kTrim.commands.aileron;
    CHECK(std::abs(offset_half) ==
          Catch::Approx(std::abs(offset_trim)).margin(1e-9));
  }
}

TEST_CASE("heading rudder integral saturates at integral_limit over integral") {
  Targets targets = kOnTarget;
  targets.yaw_mode = YawMode::kHeading;
  targets.yaw_heading_rad = 0.0;
  VehicleState state = kLevel;
  state.heading_rad = 45.0 * test::kDegree;
  state.yaw_rate_rad_s = 0.0;
  Autopilot autopilot{.trim = kTrim};
  const double i_cap =
      kGains.heading_to_rudder.limit / kGains.heading_to_rudder.i;
  for (int i = 0; i < 40 * 800; ++i) {
    autopilot.Update(targets, state);
  }
  CHECK(std::abs(autopilot.heading_rudder_integral) <= i_cap + 1e-12);
  CHECK(std::abs(autopilot.heading_rudder_integral) >= i_cap - 1e-9);
}

TEST_CASE("integrators stay bounded under a long saturating error") {
  Targets targets = kOnTarget;
  targets.calibrated_airspeed_m_s = 100.0;  // Unreachable: throttle pins at 1.
  Autopilot autopilot{.trim = kTrim};
  for (int i = 0; i < 40 * 600; ++i) {
    autopilot.Update(targets, kLevel);
  }
  // Back on target, the throttle must leave the stop within 10 s.
  ActuatorCommands out{};
  for (int i = 0; i < 400; ++i) {
    out = autopilot.Update(kOnTarget, kLevel);
  }
  CHECK(out.throttle < 1.0);
}

TEST_CASE("kAirspeed pitches nose up when fast and nose down when slow") {
  Targets targets = kOnTarget;
  targets.vertical_mode = VerticalMode::kAirspeed;
  VehicleState state = kLevel;
  SECTION("fast: the elevator pulls the nose above trim") {
    state.calibrated_airspeed_m_s += 5.0;
    Autopilot autopilot{.trim = kTrim};
    CHECK(autopilot.Update(targets, state).elevator < kTrim.commands.elevator);
  }
  SECTION("slow: the elevator pushes the nose below trim") {
    state.calibrated_airspeed_m_s -= 5.0;
    Autopilot autopilot{.trim = kTrim};
    CHECK(autopilot.Update(targets, state).elevator > kTrim.commands.elevator);
  }
}

TEST_CASE("kAirspeed leaves the climb-rate loop's memory untouched") {
  Targets targets = kOnTarget;
  targets.vertical_mode = VerticalMode::kAirspeed;
  VehicleState state = kLevel;
  state.calibrated_airspeed_m_s += 5.0;
  Autopilot autopilot{.trim = kTrim};
  autopilot.climb_rate_integral_rad = 0.05;
  autopilot.climb_rate_command_m_s = 0.5;
  for (int i = 0; i < 10; ++i) {
    autopilot.Update(targets, state);
  }
  CHECK(autopilot.climb_rate_integral_rad == 0.05);
  CHECK(autopilot.climb_rate_command_m_s == 0.5);
  CHECK(autopilot.airspeed_pitch_integral_rad > 0.0);
}
}  // namespace glidepath::fsw