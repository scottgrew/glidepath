// Runway geometry, and steering along the centerline on the ground.
#pragma once
#include "fsw/geodesy.hpp"
#include "fsw/types.hpp"
#include "fsw/units.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace glidepath::fsw {

struct Runway {
  GeoPoint threshold;  // Where the landing direction begins.
  GeoPoint far_end;
  double elevation_m;  // Threshold elevation above mean sea level.
};

// Palo Alto (KPAO) runway 31, from the FAA's surveyed runway ends (effective
// 29 October 2026): threshold 37-27.509528N 122-06.746287W at 6.7 ft, far
// end (runway 13 threshold) 37-27.825037N 122-07.059308W.
inline constexpr Runway kPaloAlto31{
    .threshold = {.latitude_rad = (37.0 + 27.509528 / 60.0) * kDegree,
                  .longitude_rad = -(122.0 + 6.746287 / 60.0) * kDegree},
    .far_end = {.latitude_rad = (37.0 + 27.825037 / 60.0) * kDegree,
                .longitude_rad = -(122.0 + 7.059308 / 60.0) * kDegree},
    .elevation_m = 6.7 * kFoot};

struct RunwayPoint {
  double along_m;  // Past the threshold.
  double cross_m;  // Right of the landing direction.
};

// The runway's local frame (origin at the threshold) and direction, worked
// out once from its surveyed ends.
struct RunwayAxis {
  explicit RunwayAxis(const Runway& runway) noexcept
      : frame(runway.threshold),
        elevation_m(runway.elevation_m),
        direction(frame.ToLocal(runway.far_end)),
        length_m(direction.norm()),
        heading_rad(std::atan2(direction.y(), direction.x())) {
    direction /= length_m;
  }

  RunwayPoint Locate(const VehicleState& state) const noexcept {
    const Eigen::Vector2d aircraft = frame.ToLocal(PositionOf(state));
    return {.along_m = aircraft.dot(direction),
            .cross_m = Cross(direction, aircraft)};
  }

  LocalFrame frame;
  double elevation_m;
  Eigen::Vector2d direction;  // Unit (north, east).
  double length_m;
  double heading_rad;
};

// Nosewheel steer per metre right of the centerline, per radian of heading
// error and per rad/s of yaw rate.
struct CenterlineGains {
  double cross = 0.1;
  double heading = 2.5;
  double yaw_rate = 0.6;
};
inline constexpr CenterlineGains kCenterline{};

// Nosewheel steer in [-1, 1] (positive turns right) that brings the aircraft
// back to the centerline; the rudder command is its negative.
inline double CenterlineSteer(const RunwayAxis& runway,
                              const VehicleState& state) noexcept {
  return std::clamp(
      -(kCenterline.cross * runway.Locate(state).cross_m +
        kCenterline.heading * WrapPi(state.heading_rad - runway.heading_rad) +
        kCenterline.yaw_rate * state.yaw_rate_rad_s),
      -1.0, 1.0);
}

}  // namespace glidepath::fsw
