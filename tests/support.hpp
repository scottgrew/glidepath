// Oracle constants and a flat-earth runway frame shared by the tests,
// written independently of fsw/.
#pragma once

#include <cmath>
#include <filesystem>
#include <numbers>

namespace glidepath::test {

inline constexpr double kDegree = std::numbers::pi / 180.0;
inline constexpr double kFoot = 0.3048;
inline constexpr double kKnot = 1852.0 / 3600.0;
inline constexpr double kNauticalMile = 1852.0;

// FAA runway ends for KPAO 13/31 (AirNav, effective 29 October 2026).
inline constexpr double kLat31 = (37.0 + 27.509528 / 60) * kDegree;
inline constexpr double kLon31 = -(122.0 + 6.746287 / 60) * kDegree;
inline constexpr double kLat13 = (37.0 + 27.825037 / 60) * kDegree;
inline constexpr double kLon13 = -(122.0 + 7.059308 / 60) * kDegree;

struct RunwayPoint {
  double along;   // Metres past the runway 31 threshold.
  double across;  // Metres right of the landing direction.
};

// Position relative to the threshold, in flat-earth metres with rounded
// radii (good to centimetres over a few kilometres).
inline RunwayPoint RunwayFrame(double latitude_rad,
                               double longitude_rad) noexcept {
  const double north = (latitude_rad - kLat31) * 6359000.0;
  const double east = (longitude_rad - kLon31) * 6386000.0 * std::cos(kLat31);
  const double far_north = (kLat13 - kLat31) * 6359000.0;
  const double far_east = (kLon13 - kLon31) * 6386000.0 * std::cos(kLat31);
  const double length = std::hypot(far_north, far_east);
  const double un = far_north / length;
  const double ue = far_east / length;
  return {.along = north * un + east * ue, .across = east * un - north * ue};
}

inline double RunwayHeadingRad() noexcept {
  const double far_north = (kLat13 - kLat31) * 6359000.0;
  const double far_east = (kLon13 - kLon31) * 6386000.0 * std::cos(kLat31);
  return std::atan2(far_east, far_north);
}

#ifdef GLIDEPATH_JSBSIM_ROOT
inline const std::filesystem::path kJsbsimRoot{GLIDEPATH_JSBSIM_ROOT};
#endif

}  // namespace glidepath::test