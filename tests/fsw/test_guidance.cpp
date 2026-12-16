// Unit guardrail for waypoint guidance as a pure function: no simulator.
// Geometry oracles are outside facts (the FAA's surveyed runway ends and
// published length for Palo Alto, KPAO); steering cases are hand-built.
#include "fsw/autopilot.hpp"
#include "fsw/geodesy.hpp"
#include "fsw/guidance.hpp"
#include "fsw/types.hpp"

#include "tests/support.hpp"

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <cmath>

namespace glidepath::fsw {

namespace {

// FAA runway ends for KPAO 13/31 (AirNav, effective 29 October 2026).
constexpr GeoPoint kThreshold31{
    .latitude_rad = (37.0 + 27.509528 / 60) * test::kDegree,
    .longitude_rad = -(122.0 + 6.746287 / 60) * test::kDegree};
constexpr GeoPoint kThreshold13{
    .latitude_rad = (37.0 + 27.825037 / 60) * test::kDegree,
    .longitude_rad = -(122.0 + 7.059308 / 60) * test::kDegree};

// A state at local point `p` (from kThreshold31) flying `course` at 40 m/s.
// The inverse map uses rounded Earth radii, independent of the fsw code;
// tests only compare points mapped the same way.
VehicleState At(const Eigen::Vector2d& p, double course_rad) {
  constexpr double kNorthRadius = 6359000.0;  // Meridian radius near 37.5 N.
  constexpr double kEastRadius = 6386000.0;   // Prime-vertical radius there.
  const double lat = kThreshold31.latitude_rad + p.x() / kNorthRadius;
  const double lon =
      kThreshold31.longitude_rad +
      p.y() / (kEastRadius * std::cos(kThreshold31.latitude_rad));
  return VehicleState{.time_s = 0.0,
                      .latitude_rad = lat,
                      .longitude_rad = lon,
                      .altitude_m = 300.0,
                      .roll_rad = 0.0,
                      .pitch_rad = 0.0,
                      .heading_rad = course_rad,
                      .roll_rate_rad_s = 0.0,
                      .pitch_rate_rad_s = 0.0,
                      .yaw_rate_rad_s = 0.0,
                      .calibrated_airspeed_m_s = 40.0,
                      .climb_rate_m_s = 0.0,
                      .north_velocity_m_s = 40.0 * std::cos(course_rad),
                      .east_velocity_m_s = 40.0 * std::sin(course_rad)};
}

Eigen::Vector2d LocalAt(const Eigen::Vector2d& p) {
  return LocalFrame(kThreshold31).ToLocal(PositionOf(At(p, 0.0)));
}

// Two legs due north: start, then (5000, 0) at 300 m and 40 m/s, then
// (10000, 0) at 400 m and 45 m/s, in local metres.
Guidance StartNorth() {
  return StartPlan({.frame = LocalFrame(kThreshold31),
                    .waypoints = {{.position = LocalAt({5000.0, 0.0}),
                                   .altitude_m = 300.0,
                                   .calibrated_airspeed_m_s = 40.0},
                                  {.position = LocalAt({10000.0, 0.0}),
                                   .altitude_m = 400.0,
                                   .calibrated_airspeed_m_s = 45.0}}},
                   At({0.0, 0.0}, 0.0));
}

}  // namespace

TEST_CASE("the local frame reproduces KPAO's surveyed runway") {
  const LocalFrame frame(kThreshold31);
  const Eigen::Vector2d far_end = frame.ToLocal(kThreshold13);
  CHECK(frame.ToLocal(kThreshold31).norm() < 1e-9);
  // FAA: 2441 ft = 744.0 m between the runway ends.
  CHECK(std::abs(far_end.norm() - 744.0) < 1.0);
  // Runway 31 points north-west.
  CHECK(far_end.x() > 0.0);
  CHECK(far_end.y() < 0.0);
}

TEST_CASE("on the path and along it, guidance commands wings level") {
  Guidance guidance = StartNorth();
  const Targets t = guidance.Update(At({1000.0, 0.0}, 0.0));
  CHECK(t.lateral_mode == LateralMode::kBank);
  CHECK(std::abs(t.bank_rad) < 0.05 * test::kDegree);
  CHECK(t.altitude_m == 300.0);
  CHECK(t.calibrated_airspeed_m_s == 40.0);
}

TEST_CASE("off the path, guidance banks back toward it") {
  SECTION("left (west) of a northbound path banks right") {
    Guidance guidance = StartNorth();
    const Targets t = guidance.Update(At({1000.0, -100.0}, 0.0));
    CHECK(t.bank_rad > 1.0 * test::kDegree);
  }
  SECTION("right (east) of a northbound path banks left") {
    Guidance guidance = StartNorth();
    const Targets t = guidance.Update(At({1000.0, 100.0}, 0.0));
    CHECK(t.bank_rad < -1.0 * test::kDegree);
  }
  SECTION("on the path but heading away to the east banks left") {
    Guidance guidance = StartNorth();
    const Targets t = guidance.Update(At({1000.0, 0.0}, 30.0 * test::kDegree));
    CHECK(t.bank_rad < -1.0 * test::kDegree);
  }
}

TEST_CASE(
    "a waypoint is passed when the aircraft crosses the line through "
    "it square to the leg") {
  Guidance guidance = StartNorth();
  // 300 m east of the path and 1 m short of the first waypoint: not passed.
  guidance.Update(At({4999.0, 300.0}, 0.0));
  CHECK(guidance.active == 0);
  // 1 m beyond it: passed, and the second waypoint's targets apply.
  const Targets t = guidance.Update(At({5001.0, 300.0}, 0.0));
  CHECK(guidance.active == 1);
  CHECK(t.altitude_m == 400.0);
  CHECK(t.calibrated_airspeed_m_s == 45.0);
}

TEST_CASE(
    "after the last waypoint the plan is complete and the last leg "
    "continues") {
  Guidance guidance = StartNorth();
  guidance.Update(At({6000.0, 0.0}, 0.0));
  guidance.Update(At({11000.0, 0.0}, 0.0));
  CHECK(guidance.complete);
  // Beyond the end, 100 m west of the extended last leg: still steers back.
  const Targets t = guidance.Update(At({12000.0, -100.0}, 0.0));
  CHECK(t.bank_rad > 1.0 * test::kDegree);
  CHECK(t.altitude_m == 400.0);
}
}  // namespace glidepath::fsw