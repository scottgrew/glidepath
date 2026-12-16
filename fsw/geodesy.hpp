// Positions on the Earth and a flat local frame around an origin. The frame
// uses the WGS84 radii at its origin, so it is most accurate near it.
#pragma once
#include "fsw/types.hpp"

#include <Eigen/Core>
#include <cmath>

namespace glidepath::fsw {

struct GeoPoint {
  double latitude_rad;  // Geodetic.
  double longitude_rad;
};

inline GeoPoint PositionOf(const VehicleState& state) noexcept {
  return {.latitude_rad = state.latitude_rad,
          .longitude_rad = state.longitude_rad};
}

// Local points are (north, east) in metres from the origin.
class LocalFrame {
 public:
  explicit LocalFrame(const GeoPoint& origin) noexcept : origin_(origin) {
    constexpr double kSemiMajorAxisM = 6378137.0;
    constexpr double kEccentricitySquared = 6.69437999014e-3;
    const double sin_lat = std::sin(origin.latitude_rad);
    const double w = std::sqrt(1.0 - kEccentricitySquared * sin_lat * sin_lat);
    metres_per_rad_ = {
        kSemiMajorAxisM * (1.0 - kEccentricitySquared) / (w * w * w),
        kSemiMajorAxisM / w * std::cos(origin.latitude_rad)};
  }

  Eigen::Vector2d ToLocal(const GeoPoint& point) const noexcept {
    return {
        (point.latitude_rad - origin_.latitude_rad) * metres_per_rad_.x(),
        (point.longitude_rad - origin_.longitude_rad) * metres_per_rad_.y()};
  }

  GeoPoint ToGeo(const Eigen::Vector2d& local) const noexcept {
    return {
        .latitude_rad = origin_.latitude_rad + local.x() / metres_per_rad_.x(),
        .longitude_rad =
            origin_.longitude_rad + local.y() / metres_per_rad_.y()};
  }

 private:
  GeoPoint origin_;
  Eigen::Vector2d metres_per_rad_;
};

// Positive when b points right of a.
inline double Cross(const Eigen::Vector2d& a,
                    const Eigen::Vector2d& b) noexcept {
  return a.x() * b.y() - a.y() * b.x();
}

}  // namespace glidepath::fsw
