#pragma once

#include "fsw/geodesy.hpp"
#include "fsw/runway.hpp"
#include "fsw/types.hpp"

#include "tests/support.hpp"

#include <cmath>

namespace glidepath::fsw {

inline Runway TestRunway() noexcept {
  return {.threshold = {.latitude_rad = 37.0 * test::kDegree,
                        .longitude_rad = -122.0 * test::kDegree},
          .far_end = {.latitude_rad = 37.01 * test::kDegree,
                      .longitude_rad = -122.01 * test::kDegree},
          .elevation_m = 2.0 * test::kFoot};
}

inline double RunwayHeading(const Runway& runway) noexcept {
  const LocalPoint u = ToLocal(runway.far_end, runway.threshold);
  return std::atan2(u.east_m, u.north_m);
}

inline GeoPoint RunwayPointAt(const Runway& runway, double along_m,
                              double cross_m) noexcept {
  const LocalPoint u = ToLocal(runway.far_end, runway.threshold);
  const double len = std::hypot(u.north_m, u.east_m);
  const LocalPoint un{.north_m = u.north_m / len, .east_m = u.east_m / len};
  const LocalPoint local{.north_m = along_m * un.north_m - cross_m * un.east_m,
                         .east_m = along_m * un.east_m + cross_m * un.north_m};
  return ToGeo(local, runway.threshold);
}

}  // namespace glidepath::fsw