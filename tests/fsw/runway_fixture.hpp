#pragma once

#include "fsw/geodesy.hpp"
#include "fsw/runway.hpp"
#include "fsw/types.hpp"

#include "tests/support.hpp"

#include <Eigen/Core>
#include <cmath>

namespace glidepath::fsw {

inline Runway TestRunway() noexcept {
  return {.threshold = {.latitude_rad = 37.0 * test::kDegree,
                        .longitude_rad = -122.0 * test::kDegree},
          .far_end = {.latitude_rad = 37.01 * test::kDegree,
                      .longitude_rad = -122.01 * test::kDegree},
          .elevation_m = 2.0 * test::kFoot};
}

// Unit (north, east) from the threshold to the far end, worked out here rather
// than read from RunwayAxis.
inline Eigen::Vector2d RunwayDirection(const Runway& runway) noexcept {
  return LocalFrame(runway.threshold).ToLocal(runway.far_end).normalized();
}

inline double RunwayHeading(const Runway& runway) noexcept {
  const Eigen::Vector2d u = RunwayDirection(runway);
  return std::atan2(u.y(), u.x());
}

inline GeoPoint RunwayPointAt(const Runway& runway, double along_m,
                              double cross_m) noexcept {
  const Eigen::Vector2d u = RunwayDirection(runway);
  return LocalFrame(runway.threshold)
      .ToGeo(along_m * u + cross_m * Eigen::Vector2d(-u.y(), u.x()));
}

}  // namespace glidepath::fsw
