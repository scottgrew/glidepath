// Cascaded PID autopilot holding altitude, heading and calibrated airspeed.
// Update runs once per flight-software cycle (kControlRateHz): the same
// inputs and memory give the same outputs. No heap, no exceptions.
#pragma once
#include "fsw/types.hpp"
#include "fsw/units.hpp"

#include <array>
#include <cstdint>
#include <numbers>
#include <optional>

namespace glidepath::fsw {

// A heading to hold, or a bank angle from guidance.
enum class LateralMode : std::uint8_t { kHeading, kBank };
// An altitude to hold, a climb rate (the glideslope and the flare: the
// altitude loop would lag a moving target), or pitch holding calibrated
// airspeed, for gliding.
enum class VerticalMode : std::uint8_t { kAltitude, kClimbRate, kAirspeed };
// Throttle from the airspeed loop, or set directly.
enum class ThrottleMode : std::uint8_t { kAirspeed, kDirect };
// Rudder damping yaw against the coordinated-turn rate, or holding the nose on
// yaw_heading_rad (the de-crab before touchdown in a crosswind).
enum class YawMode : std::uint8_t { kCoordinated, kHeading };

struct Targets {
  double altitude_m = 0.0;
  double heading_rad = 0.0;  // True; any value, the error is wrapped.
  double calibrated_airspeed_m_s = 0.0;
  LateralMode lateral_mode = LateralMode::kHeading;
  double bank_rad = 0.0;  // Used in kBank mode; limited like the heading law.
  VerticalMode vertical_mode = VerticalMode::kAltitude;
  double climb_rate_m_s = 0.0;
  ThrottleMode throttle_mode = ThrottleMode::kAirspeed;
  double throttle = 0.0;
  double flaps = 0.0;
  YawMode yaw_mode = YawMode::kCoordinated;
  double yaw_heading_rad = 0.0;
  double min_pitch_rad = -std::numbers::pi;  // Floor under the pitch command.
};

inline constexpr auto kTargetFields = std::to_array<Field<Targets>>({
    {"altitude_m", &Targets::altitude_m},
    {"heading_rad", &Targets::heading_rad},
    {"calibrated_airspeed_m_s", &Targets::calibrated_airspeed_m_s},
    {"bank_rad", &Targets::bank_rad},
    {"climb_rate_m_s", &Targets::climb_rate_m_s},
    {"throttle", &Targets::throttle},
});

// What landing or takeoff asks for in one cycle.
struct Step {
  Targets targets{};                       // For the autopilot, in the air.
  std::optional<ActuatorCommands> ground;  // On the wheels: used as they are.
  std::optional<double> rudder;  // Replaces the autopilot's while wheels steer.
  bool done = false;             // Stopped on the runway.
};

// The operating point the loops work around, taken from the trim.
struct Trim {
  ActuatorCommands commands;
  double pitch_rad;
  double calibrated_airspeed_m_s;
};

// Proportional and integral gain, and the limit on the integral term in the
// units of the loop's output.
struct PiGains {
  double p;
  double i;
  double limit;
};

// Tuned on the c172p trimmed at 4000 ft / 100 kt. Measured closed-loop
// (JSBSim, 40 Hz): 500 ft climb settles inside 15 ft at 53.8 s with 1.7 ft
// overshoot; 90 deg turn inside 2 deg at 29.0 s with 26.2 deg peak bank;
// 10 kt slowdown inside 2 kt at 18.9 s holding altitude within 4.7 ft.
struct Gains {
  double altitude_to_climb_rate = 0.2;  // (m/s) per m of altitude error.
  double max_climb_rate_m_s = 3.0;
  double climb_rate_slew_m_s2 = 1.0;
  PiGains climb_rate_to_pitch{.p = 0.04, .i = 0.01, .limit = 0.2};
  PiGains airspeed_to_pitch{.p = 0.02, .i = 0.004, .limit = 12.0 * kDegree};
  double max_pitch_offset_rad = 12.0 * kDegree;  // Around trim pitch.
  PiGains pitch_to_elevator{.p = 2.0, .i = 0.5, .limit = 0.3};
  double pitch_rate_damping = 0.6;  // Elevator per rad/s of pitch rate.
  double max_gain_scale = 4.0;      // Cap of the dynamic-pressure schedule.
  // Rudder that holds yaw_heading_rad. With real wind, 4/1 left 1.8-3.9 deg
  // of heading at a 10 kt touchdown; 12 and 16 overshoot.
  PiGains heading_to_rudder{.p = 8.0, .i = 3.0, .limit = 0.5};
  PiGains airspeed_to_throttle{.p = 0.06, .i = 0.012, .limit = 0.5};
  double heading_to_bank = 1.0;  // rad of bank per rad of heading error.
  double max_bank_rad = 25.0 * kDegree;
  double bank_slew_rad_s = 5.0 * kDegree;
  PiGains bank_to_aileron{.p = 1.2, .i = 0.1, .limit = 0.2};
  double roll_rate_damping = 0.25;  // Aileron per rad/s of roll rate.
  double yaw_damping = 1.0;         // Rudder per rad/s of uncoordinated yaw.
  double surface_slew_per_s = 1.0;  // Elevator, aileron, rudder rate limit.
};
inline constexpr Gains kGains{};

// The trim it was engaged at, and everything carried from cycle to cycle.
// Integrals are stored as their contribution to the loop output, except
// heading_rudder_integral, which is in rad s.
struct Autopilot {
  // One cycle. A non-finite target or state field returns last_commands
  // unchanged and sets held_on_bad_input; a good cycle clears it.
  ActuatorCommands Update(const Targets& targets,
                          const VehicleState& state) noexcept;

  Trim trim{};
  ActuatorCommands last_commands = trim.commands;
  double climb_rate_command_m_s = 0.0;
  double bank_command_rad = 0.0;
  double climb_rate_integral_rad = 0.0;
  double airspeed_pitch_integral_rad = 0.0;
  double pitch_integral = 0.0;
  double airspeed_integral = 0.0;
  double bank_integral = 0.0;
  double heading_rudder_integral = 0.0;
  bool held_on_bad_input = false;

 private:
  double PitchCommand(const Targets& targets,
                      const VehicleState& state) noexcept;
  double RudderCorrection(const Targets& targets, const VehicleState& state,
                          double gain_scale) noexcept;
};

}  // namespace glidepath::fsw
