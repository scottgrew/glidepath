#include "fsw/landing.hpp"

#include "fsw/autopilot.hpp"
#include "fsw/geodesy.hpp"
#include "fsw/runway.hpp"
#include "fsw/types.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace glidepath::fsw {
namespace {

void Decrab(const RunwayAxis& runway, const RunwayPoint& at,
            const Eigen::Vector2d& velocity, Targets& targets) noexcept {
  const DecrabGains& gains = kLanding.decrab;
  const double drift_right = Cross(runway.direction, velocity);
  targets.lateral_mode = LateralMode::kBank;
  targets.bank_rad = std::clamp(
      -(gains.cross_velocity * drift_right + gains.cross_track * at.cross_m),
      -gains.max_bank_rad, gains.max_bank_rad);
  targets.yaw_mode = YawMode::kHeading;
  targets.yaw_heading_rad = runway.heading_rad;
}

}  // namespace

Step Landing::Update(const VehicleState& state, double throttle) noexcept {
  const double h_main = state.height_above_ground_m - kMainGearHeightM;
  const Eigen::Vector2d velocity(state.north_velocity_m_s,
                                 state.east_velocity_m_s);
  const double ground_speed = velocity.norm();

  if (phase == LandingPhase::kApproach && h_main < kLanding.flare_height_m) {
    phase = LandingPhase::kFlare;
    flare_time_constant_s =
        h_main /
        std::max(-state.climb_rate_m_s - kLanding.touchdown_sink_m_s, 0.2);
    flare_entry_height_m = h_main;
    flare_entry_pitch_rad = state.pitch_rad;
  } else if (phase == LandingPhase::kFlare && state.main_gear_on_ground) {
    phase = LandingPhase::kRollout;
  } else if (phase == LandingPhase::kRollout && state.nose_gear_on_ground &&
             ground_speed < kLanding.stopped_speed_m_s) {
    phase = LandingPhase::kStopped;
  }

  if (phase == LandingPhase::kRollout || phase == LandingPhase::kStopped) {
    const double level_wings =
        -(kLanding.rollout_roll_to_aileron * state.roll_rad +
          kLanding.rollout_roll_rate_damping * state.roll_rate_rad_s);
    return {.ground = {{.elevator = 0.0,
                        .aileron = std::clamp(level_wings, -1.0, 1.0),
                        .rudder = -CenterlineSteer(runway, state),
                        .throttle = 0.0,
                        .flaps = 1.0,
                        .brakes =
                            state.nose_gear_on_ground ? kLanding.brakes : 0.0}},
            .done = phase == LandingPhase::kStopped};
  }

  const bool flare = phase == LandingPhase::kFlare;
  const RunwayPoint at = runway.Locate(state);
  Targets targets = flare ? Targets{} : guidance.Update(state);
  targets.vertical_mode = VerticalMode::kClimbRate;
  targets.flaps = 1.0;
  if (flare || h_main < kLanding.decrab.start_height_m) {
    Decrab(runway, at, velocity, targets);
  }
  if (flare) {
    targets.climb_rate_m_s = -(std::max(h_main, 0.0) / flare_time_constant_s +
                               kLanding.touchdown_sink_m_s);
    const double progress =
        std::clamp(1.0 - h_main / flare_entry_height_m, 0.0, 1.0);
    targets.min_pitch_rad =
        flare_entry_pitch_rad +
        progress * (kLanding.flare_pitch_rad - flare_entry_pitch_rad);
    targets.throttle_mode = ThrottleMode::kDirect;
    targets.throttle =
        std::max(0.0, throttle - kControlPeriodS / kLanding.idle_ramp_s);
  } else {
    const double slope = std::tan(kLanding.glideslope_rad);
    const double on_slope = slope * (kLanding.aim_point_m - at.along_m);
    const double height = state.altitude_m - runway.elevation_m;
    targets.climb_rate_m_s =
        -ground_speed * slope + kLanding.glideslope_gain * (on_slope - height);
    targets.calibrated_airspeed_m_s = kLanding.approach_airspeed_m_s;
  }
  return {.targets = targets};
}

}  // namespace glidepath::fsw
