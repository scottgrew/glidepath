// Automatic landing: glideslope approach, flare, rollout and stop on a runway.
#pragma once
#include "fsw/autopilot.hpp"
#include "fsw/guidance.hpp"
#include "fsw/runway.hpp"
#include "fsw/types.hpp"
#include "fsw/units.hpp"

#include <cstdint>

namespace glidepath::fsw {

enum class LandingPhase : std::uint8_t {
  kApproach,
  kFlare,
  kRollout,
  kStopped
};

// Banks against drift across the runway and holds the nose on the runway
// heading from start_height_m down to touchdown: 10 kt crosswind from either
// side lands within 1.5 m and 1.2 deg.
struct DecrabGains {
  double start_height_m = 30.0;  // Main gear above the runway.
  // Bank per m/s drifting right. 0.15 drove a +-8 deg bank oscillation in the
  // de-crab and a 1.23 m/s touchdown in a 10 kt crosswind.
  double cross_velocity = 0.08;
  double cross_track = 0.05;  // Bank per m right of the centerline.
  double max_bank_rad = 10.0 * kDegree;
};

// Measured on the c172p.
struct LandingGains {
  double glideslope_rad = 3.0 * kDegree;
  double aim_point_m = 150.0;     // Past the threshold.
  double glideslope_gain = 0.15;  // (m/s of climb) per m of error.
  double approach_airspeed_m_s = 60.0 * kKnot;
  double flare_height_m = 6.0;
  double flare_pitch_rad = 7.0 * kDegree;
  DecrabGains decrab{};
  double touchdown_sink_m_s = 0.2;
  double idle_ramp_s = 2.0;  // From flare throttle to idle.
  double brakes = 0.8;       // Once the nose wheel is down.
  // Rollout wings level: aileron per rad of roll and per rad/s of roll rate.
  // Without it a 10 kt right crosswind lifted the upwind wing (22 deg roll).
  double rollout_roll_to_aileron = 4.0;
  double rollout_roll_rate_damping = 0.25;
  double stopped_speed_m_s = 0.3;
};
inline constexpr LandingGains kLanding{};

struct Landing {
  // One cycle. `throttle` is the last throttle command; the flare ramps it
  // down to idle.
  Step Update(const VehicleState& state, double throttle) noexcept;

  RunwayAxis runway;
  Guidance guidance;  // Lateral guidance on the approach.
  LandingPhase phase = LandingPhase::kApproach;
  // Set at flare entry.
  double flare_time_constant_s = 0.0;
  double flare_entry_height_m = 0.0;  // Main gear above the runway.
  double flare_entry_pitch_rad = 0.0;
};

}  // namespace glidepath::fsw
