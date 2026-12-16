#include "fsw/takeoff.hpp"

#include "fsw/autopilot.hpp"
#include "fsw/runway.hpp"
#include "fsw/types.hpp"

#include <algorithm>

namespace glidepath::fsw {

Step Takeoff::Update(const VehicleState& state) noexcept {
  const double height = state.height_above_ground_m;
  if (phase == TakeoffPhase::kRoll &&
      state.calibrated_airspeed_m_s >= kTakeoff.rotate_airspeed_m_s) {
    phase = TakeoffPhase::kRotate;
  }
  if (phase == TakeoffPhase::kRotate && !state.main_gear_on_ground &&
      height - kMainGearHeightM > kTakeoff.liftoff_height_m) {
    phase = TakeoffPhase::kClimb;
  }
  if (phase == TakeoffPhase::kClimb && height >= kTakeoff.target_height_m) {
    phase = TakeoffPhase::kDone;
  }

  const double rudder = -CenterlineSteer(runway, state);
  if (phase == TakeoffPhase::kRoll) {
    return {.ground = ActuatorCommands{.rudder = rudder, .throttle = 1.0}};
  }
  if (phase == TakeoffPhase::kRotate) {
    Step step{.targets = {.lateral_mode = LateralMode::kBank,
                          .vertical_mode = VerticalMode::kClimbRate,
                          .throttle_mode = ThrottleMode::kDirect,
                          .throttle = 1.0,
                          .min_pitch_rad = kTakeoff.rotate_pitch_rad}};
    if (state.main_gear_on_ground) {
      step.rudder = rudder;
    }
    return step;
  }

  Targets targets = guidance.Update(state);
  if (phase == TakeoffPhase::kClimb) {
    targets.vertical_mode = VerticalMode::kClimbRate;
    targets.climb_rate_m_s =
        std::min(
            kTakeoff.climb_rate_m_s,
            kTakeoff.climb_height_gain * (kTakeoff.target_height_m - height)) +
        kTakeoff.climb_airspeed_gain *
            (state.calibrated_airspeed_m_s - kTakeoff.climb_airspeed_m_s);
    targets.throttle_mode = ThrottleMode::kDirect;
    targets.throttle = 1.0;
  } else {
    targets.altitude_m = runway.elevation_m + kTakeoff.target_height_m;
    targets.calibrated_airspeed_m_s = kTakeoff.climb_airspeed_m_s;
  }
  return {.targets = targets};
}

}  // namespace glidepath::fsw
