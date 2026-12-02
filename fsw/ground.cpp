#include "fsw/ground.hpp"

#include "fsw/geodesy.hpp"
#include "fsw/runway.hpp"
#include "fsw/types.hpp"

#include "fsw/units.hpp"

#include <algorithm>
#include <cmath>

namespace glidepath::fsw {

RunwayFrame RunwayFrameOf(const Runway& runway,
                          const VehicleState& state) noexcept {
  const LocalPoint aircraft =
      ToLocal(GeoPoint{.latitude_rad = state.latitude_rad,
                       .longitude_rad = state.longitude_rad},
              runway.threshold);
  // Divided by the length, not multiplied by its inverse as Unit does: the
  // landing and takeoff flights depend on these bits.
  const LocalPoint far = ToLocal(runway.far_end, runway.threshold);
  const double length = std::hypot(far.north_m, far.east_m);
  const LocalPoint u_hat{.north_m = far.north_m / length,
                         .east_m = far.east_m / length};
  return RunwayFrame{.u_hat = u_hat,
                     .along_m = Dot(aircraft, u_hat),
                     // Cross(aircraft, u) is positive left of the runway
                     // direction; cross_m is positive right, so negate it.
                     .cross_m = -Cross(aircraft, u_hat),
                     .heading_rad = std::atan2(u_hat.east_m, u_hat.north_m)};
}

double CenterlineSteer(const CenterlineGains& gains, const RunwayFrame& frame,
                       const VehicleState& state) noexcept {
  const double heading_err = WrapPi(state.heading_rad - frame.heading_rad);
  return std::clamp(
      -(gains.cross * frame.cross_m + gains.heading * heading_err +
        gains.yaw_rate * state.yaw_rate_rad_s),
      -1.0, 1.0);
}

}  // namespace glidepath::fsw