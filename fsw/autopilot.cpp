#include "fsw/autopilot.hpp"
#include "fsw/types.hpp"
#include "fsw/units.hpp"

#include <algorithm>
#include <cmath>

namespace glidepath::fsw {
namespace {

// The turn rate and the gain schedule divide by airspeed.
constexpr double kMinAirspeed = 1.0;

double Slew(double target, double previous, double rate_per_s) noexcept {
  return std::clamp(target, previous - rate_per_s * kControlPeriodS,
                    previous + rate_per_s * kControlPeriodS);
}

// One PI loop: output = base + scale * (damping + sign * (p * error +
// integral)), clamped to [low, high]. `sign` is -1 when the output falls as
// the error rises (negative elevator raises the nose).
struct PiLoop {
  PiGains gains{};
  double base = 0.0;
  double low = -1.0;
  double high = 1.0;
  double sign = 1.0;
  double scale = 1.0;
  double damping = 0.0;
};

// Conditional integration: while the output is pinned at a limit and the
// error pushes it further, the integral does not grow, so it never winds up.
double RunLoop(const PiLoop& loop, double error, double& integral) noexcept {
  const auto output = [&] {
    return loop.base +
           loop.scale *
               (loop.damping + loop.sign * (loop.gains.p * error + integral));
  };
  const double raw = output();
  const double push = loop.sign * error;
  if ((raw < loop.high || push <= 0) && (raw > loop.low || push >= 0)) {
    integral = std::clamp(integral + loop.gains.i * kControlPeriodS * error,
                          -loop.gains.limit, loop.gains.limit);
  }
  return std::clamp(output(), loop.low, loop.high);
}

}  // namespace

// Pitch from the climb-rate loop (altitude and climb-rate modes) or from the
// airspeed loop, nose up when fast.
double Autopilot::PitchCommand(const Targets& targets,
                               const VehicleState& state) noexcept {
  PiLoop loop{.gains = kGains.climb_rate_to_pitch,
              .base = trim.pitch_rad,
              .low = trim.pitch_rad - kGains.max_pitch_offset_rad,
              .high = trim.pitch_rad + kGains.max_pitch_offset_rad};
  if (targets.vertical_mode == VerticalMode::kAirspeed) {
    loop.gains = kGains.airspeed_to_pitch;
    return RunLoop(
        loop, state.calibrated_airspeed_m_s - targets.calibrated_airspeed_m_s,
        airspeed_pitch_integral_rad);
  }
  const double climb_rate =
      targets.vertical_mode == VerticalMode::kClimbRate
          ? targets.climb_rate_m_s
          : std::clamp(kGains.altitude_to_climb_rate *
                           (targets.altitude_m - state.altitude_m),
                       -kGains.max_climb_rate_m_s, kGains.max_climb_rate_m_s);
  climb_rate_command_m_s =
      Slew(climb_rate, climb_rate_command_m_s, kGains.climb_rate_slew_m_s2);
  return RunLoop(loop, climb_rate_command_m_s - state.climb_rate_m_s,
                 climb_rate_integral_rad);
}

double Autopilot::RudderCorrection(const Targets& targets,
                                   const VehicleState& state,
                                   double gain_scale) noexcept {
  if (targets.yaw_mode == YawMode::kCoordinated) {
    heading_rudder_integral = 0.0;
    // Positive rudder yaws the nose left, so excess right yaw rate gets
    // positive rudder.
    const double coordinated_yaw_rate =
        kGravity * std::tan(state.roll_rad) /
        std::max(state.calibrated_airspeed_m_s, kMinAirspeed);
    return kGains.yaw_damping * (state.yaw_rate_rad_s - coordinated_yaw_rate);
  }
  const PiGains& gains = kGains.heading_to_rudder;
  const double error = WrapPi(state.heading_rad - targets.yaw_heading_rad);
  const double limit = gains.limit / gains.i;
  heading_rudder_integral = std::clamp(
      heading_rudder_integral + error * kControlPeriodS, -limit, limit);
  return gain_scale * (gains.p * error + gains.i * heading_rudder_integral +
                       kGains.yaw_damping * state.yaw_rate_rad_s);
}

ActuatorCommands Autopilot::Update(const Targets& targets,
                                   const VehicleState& state) noexcept {
  held_on_bad_input =
      !AllFinite(kTargetFields, targets) || !AllFinite(kStateFields, state);
  if (held_on_bad_input) {
    return last_commands;
  }

  // Surface authority grows with dynamic pressure, so gains fall with it.
  const double speed_ratio =
      trim.calibrated_airspeed_m_s /
      std::max(state.calibrated_airspeed_m_s, kMinAirspeed);
  const double gain_scale =
      std::min(speed_ratio * speed_ratio, kGains.max_gain_scale);

  const double pitch_command =
      std::max(PitchCommand(targets, state), targets.min_pitch_rad);
  const double elevator =
      RunLoop({.gains = kGains.pitch_to_elevator,
               .base = trim.commands.elevator,
               .sign = -1.0,
               .scale = gain_scale,
               .damping = kGains.pitch_rate_damping * state.pitch_rate_rad_s},
              pitch_command - state.pitch_rad, pitch_integral);

  const double throttle = targets.throttle_mode == ThrottleMode::kDirect
                              ? std::clamp(targets.throttle, 0.0, 1.0)
                              : RunLoop({.gains = kGains.airspeed_to_throttle,
                                         .base = trim.commands.throttle,
                                         .low = 0.0},
                                        targets.calibrated_airspeed_m_s -
                                            state.calibrated_airspeed_m_s,
                                        airspeed_integral);

  const double bank = targets.lateral_mode == LateralMode::kBank
                          ? targets.bank_rad
                          : kGains.heading_to_bank *
                                WrapPi(targets.heading_rad - state.heading_rad);
  bank_command_rad =
      Slew(std::clamp(bank, -kGains.max_bank_rad, kGains.max_bank_rad),
           bank_command_rad, kGains.bank_slew_rad_s);

  // The roll loop follows the schedule only in the de-crab, where it was
  // measured; takeoff, below trim speed, was tuned unscheduled.
  const double roll_scale =
      targets.yaw_mode == YawMode::kHeading ? gain_scale : 1.0;
  const PiGains& roll = kGains.bank_to_aileron;
  const double aileron = RunLoop(
      {.gains = {.p = roll_scale * roll.p,
                 .i = roll_scale * roll.i,
                 .limit = roll.limit},
       .base = trim.commands.aileron -
               roll_scale * kGains.roll_rate_damping * state.roll_rate_rad_s},
      bank_command_rad - state.roll_rad, bank_integral);

  const double rudder = std::clamp(
      trim.commands.rudder + RudderCorrection(targets, state, gain_scale), -1.0,
      1.0);

  const double slew = kGains.surface_slew_per_s;
  last_commands = {.elevator = Slew(elevator, last_commands.elevator, slew),
                   .aileron = Slew(aileron, last_commands.aileron, slew),
                   .rudder = Slew(rudder, last_commands.rudder, slew),
                   .throttle = throttle,
                   .flaps = targets.flaps,
                   .brakes = 0.0};
  return last_commands;
}

}  // namespace glidepath::fsw
