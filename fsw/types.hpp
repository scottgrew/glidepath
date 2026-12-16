// Interface types of the flight software. Nothing under fsw/ includes the
// simulator or JSBSim; the simulator adapts to these types.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <utility>

namespace glidepath::fsw {

inline constexpr double kControlRateHz = 40.0;  // Flight software cycle.
inline constexpr double kControlPeriodS = 1.0 / kControlRateHz;

// Normalised surface and throttle commands. elevator, aileron and rudder span
// [-1, 1]; throttle spans [0, 1]. Negative elevator raises the nose, positive
// aileron rolls right, positive rudder yaws the nose left.
struct ActuatorCommands {
  double elevator;
  double aileron;
  double rudder;
  double throttle;
  double flaps;   // [0, 1]
  double brakes;  // [0, 1], both main wheels
};

// Aircraft state in SI units. The simulator reports the true state in this
// form; the flight software's estimate uses the same form.
struct VehicleState {
  double time_s;
  double latitude_rad;  // Geodetic.
  double longitude_rad;
  double altitude_m;  // Above mean sea level.
  double roll_rad;
  double pitch_rad;
  double heading_rad;      // True, [0, 2*pi), 0 north, pi/2 east.
  double roll_rate_rad_s;  // Body axes.
  double pitch_rate_rad_s;
  double yaw_rate_rad_s;
  double calibrated_airspeed_m_s;
  double climb_rate_m_s;      // Positive up.
  double north_velocity_m_s;  // Over the ground.
  double east_velocity_m_s;
  double height_above_ground_m;  // CG above the terrain below it.
  bool main_gear_on_ground;      // Either main wheel (squat switch).
  bool nose_gear_on_ground;
  bool operator==(const VehicleState&) const = default;
};

// CG height above the main wheels, from the c172p at rest.
inline constexpr double kMainGearHeightM = 1.32;

// Names one double member of a record, for checks, logs and telemetry.
template <typename Record>
using Field = std::pair<const char*, double Record::*>;

inline constexpr auto kStateFields = std::to_array<Field<VehicleState>>({
    {"time_s", &VehicleState::time_s},
    {"latitude_rad", &VehicleState::latitude_rad},
    {"longitude_rad", &VehicleState::longitude_rad},
    {"altitude_m", &VehicleState::altitude_m},
    {"roll_rad", &VehicleState::roll_rad},
    {"pitch_rad", &VehicleState::pitch_rad},
    {"heading_rad", &VehicleState::heading_rad},
    {"roll_rate_rad_s", &VehicleState::roll_rate_rad_s},
    {"pitch_rate_rad_s", &VehicleState::pitch_rate_rad_s},
    {"yaw_rate_rad_s", &VehicleState::yaw_rate_rad_s},
    {"calibrated_airspeed_m_s", &VehicleState::calibrated_airspeed_m_s},
    {"climb_rate_m_s", &VehicleState::climb_rate_m_s},
    {"north_velocity_m_s", &VehicleState::north_velocity_m_s},
    {"east_velocity_m_s", &VehicleState::east_velocity_m_s},
    {"height_above_ground_m", &VehicleState::height_above_ground_m},
});

inline constexpr auto kCommandFields = std::to_array<Field<ActuatorCommands>>({
    {"elevator", &ActuatorCommands::elevator},
    {"aileron", &ActuatorCommands::aileron},
    {"rudder", &ActuatorCommands::rudder},
    {"throttle", &ActuatorCommands::throttle},
    {"flaps", &ActuatorCommands::flaps},
    {"brakes", &ActuatorCommands::brakes},
});

template <typename Record, std::size_t N>
bool AllFinite(const std::array<Field<Record>, N>& fields,
               const Record& record) noexcept {
  return std::ranges::all_of(fields, [&](const Field<Record>& field) {
    return std::isfinite(record.*field.second);
  });
}

}  // namespace glidepath::fsw
