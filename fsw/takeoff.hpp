// Runway takeoff: ground roll, rotation, climb-out and level-off.
#pragma once
#include "fsw/autopilot.hpp"
#include "fsw/guidance.hpp"
#include "fsw/runway.hpp"
#include "fsw/types.hpp"
#include "fsw/units.hpp"

#include <cstdint>

namespace glidepath::fsw {

enum class TakeoffPhase : std::uint8_t { kRoll, kRotate, kClimb, kDone };

// Measured on the c172p.
struct TakeoffGains {
  double rotate_airspeed_m_s = 55.0 * kKnot;
  double rotate_pitch_rad = 10.0 * kDegree;  // The pitch floor from rotation.
  double liftoff_height_m = 3.0;             // Main gear above the runway.
  double climb_rate_m_s = 3.5;
  double climb_height_gain = 0.2;            // Per s, toward the target height.
  double climb_airspeed_m_s = 74.0 * kKnot;  // Vy.
  double climb_airspeed_gain = 0.3;          // (m/s of climb) per m/s above Vy.
  double target_height_m = 1000.0 * kFoot;   // Above the runway.
};
inline constexpr TakeoffGains kTakeoff{};

struct Takeoff {
  Step Update(const VehicleState& state) noexcept;

  RunwayAxis runway;
  Guidance guidance;  // Lateral guidance on the climb.
  TakeoffPhase phase = TakeoffPhase::kRoll;
};

}  // namespace glidepath::fsw
