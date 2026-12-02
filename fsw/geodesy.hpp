// Positions on the Earth and a flat local north/east frame for guidance. The
// frame uses the WGS84 radii at its origin, so it is most accurate near the
// origin; guidance puts the origin at the runway threshold.
#pragma once

#include <cmath>

namespace glidepath::fsw {

struct GeoPoint {
  double latitude_rad;  // Geodetic.
  double longitude_rad;
};

struct LocalPoint {
  double north_m;
  double east_m;
};

LocalPoint ToLocal(const GeoPoint& point, const GeoPoint& origin) noexcept;
GeoPoint ToGeo(const LocalPoint& point, const GeoPoint& origin) noexcept;

inline double Dot(const LocalPoint& a, const LocalPoint& b) noexcept {
  return a.north_m * b.north_m + a.east_m * b.east_m;
}

inline double Cross(const LocalPoint& a, const LocalPoint& b) noexcept {
  return a.north_m * b.east_m - a.east_m * b.north_m;
}

inline LocalPoint Subtract(const LocalPoint& a, const LocalPoint& b) noexcept {
  return {.north_m = a.north_m - b.north_m, .east_m = a.east_m - b.east_m};
}

inline LocalPoint Scale(const LocalPoint& v, double s) noexcept {
  return {.north_m = v.north_m * s, .east_m = v.east_m * s};
}

inline LocalPoint Unit(const LocalPoint& v) noexcept {
  const double length = std::hypot(v.north_m, v.east_m);
  if (length < 1e-9) {
    return {.north_m = 1.0, .east_m = 0.0};
  }
  return Scale(v, 1.0 / length);
}

}  // namespace glidepath::fsw