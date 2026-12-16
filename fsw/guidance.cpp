#include "fsw/guidance.hpp"

#include "fsw/autopilot.hpp"
#include "fsw/geodesy.hpp"
#include "fsw/runway.hpp"
#include "fsw/types.hpp"
#include "fsw/units.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace glidepath::fsw {
namespace {

// Measured on the KPAO approach scenario: crosses the final approach fix
// 0.1 m and the threshold 0.2 m off the centerline. A 17 s period kept the
// aircraft weaving +/-300 m against the autopilot's 5 deg/s bank slew.
constexpr double kL1PeriodS = 25.0;
constexpr double kL1Damping = 0.75;

}  // namespace

FlightPlan StraightIn(const RunwayAxis& runway) {
  const auto at = [&](double along_m, double altitude_ft) {
    return Waypoint{.position = along_m * runway.direction,
                    .altitude_m = altitude_ft * kFoot,
                    .calibrated_airspeed_m_s = 80.0 * kKnot};
  };
  return {.frame = runway.frame,
          .waypoints = {at(-4.0 * kNauticalMile, 1300.0), at(0.0, 1000.0),
                        at(runway.length_m, 1000.0)}};
}

Guidance StartPlan(FlightPlan plan, const VehicleState& state) {
  const Eigen::Vector2d start = plan.frame.ToLocal(PositionOf(state));
  return {.plan = std::move(plan), .leg_start = start};
}

Targets Guidance::Update(const VehicleState& state) noexcept {
  const Eigen::Vector2d aircraft = plan.frame.ToLocal(PositionOf(state));
  const auto passed = [&] {
    const Eigen::Vector2d& waypoint = plan.waypoints[active].position;
    const Eigen::Vector2d leg = waypoint - leg_start;
    return leg.norm() < 1.0 || (aircraft - waypoint).dot(leg) >= 0.0;
  };
  while (!complete && passed()) {
    if (active + 1 == plan.waypoints.size()) {
      complete = true;
    } else {
      leg_start = plan.waypoints[active++].position;
    }
  }

  const Waypoint& waypoint = plan.waypoints[active];
  const Eigen::Vector2d leg = (waypoint.position - leg_start).normalized();
  const Eigen::Vector2d velocity(state.north_velocity_m_s,
                                 state.east_velocity_m_s);
  const double speed = std::max(velocity.norm(), 1.0);
  const double l1 = kL1Damping * kL1PeriodS * speed / std::numbers::pi;
  constexpr double kMaxSine = std::numbers::sqrt2 / 2.0;
  const double intercept = std::asin(
      std::clamp(Cross(aircraft - leg_start, leg) / l1, -kMaxSine, kMaxSine));
  const double course_error =
      std::atan2(Cross(velocity, leg), velocity.dot(leg));
  const double nu = std::clamp(intercept + course_error,
                               -std::numbers::pi / 2.0, std::numbers::pi / 2.0);
  const double lateral_acceleration =
      4.0 * kL1Damping * kL1Damping * speed * speed / l1 * std::sin(nu);

  return {.altitude_m = waypoint.altitude_m,
          .heading_rad = std::atan2(leg.y(), leg.x()),
          .calibrated_airspeed_m_s = waypoint.calibrated_airspeed_m_s,
          .lateral_mode = LateralMode::kBank,
          .bank_rad = std::atan(lateral_acceleration / kGravity)};
}

}  // namespace glidepath::fsw
