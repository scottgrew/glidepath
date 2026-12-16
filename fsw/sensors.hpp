// What the sensors report each cycle, and their noise.
#pragma once
#include "fsw/geodesy.hpp"
#include "fsw/units.hpp"

#include <Eigen/Core>
#include <optional>

namespace glidepath::fsw {

struct ImuSample {
  Eigen::Vector3d gyro_rad_s;
  Eigen::Vector3d accel_m_s2;  // Specific force, body axes.
};

struct GnssSample {
  GeoPoint position;  // No vertical position measurement.
  Eigen::Vector3d velocity_ned_m_s;
};

// One cycle's samples; a sensor that did not report is empty.
struct SensorFrame {
  double time_s{};
  std::optional<ImuSample> imu;
  std::optional<GnssSample> gnss;
  std::optional<double> baro_pa;
  std::optional<Eigen::Vector3d> mag_nt;
  std::optional<double> pitot_pa;  // Differential pressure.
  std::optional<double> radar_m;   // Height over the runway plane.
  bool main_gear_on_ground{};
  bool nose_gear_on_ground{};  // Squat switches: no noise.
};

// One-sigma noise, and how many control cycles pass between samples. The IMU
// and the radar altimeter report every cycle.
struct SensorSpecs {
  double gyro_noise_rad_s = 0.00044 * kDegree;
  double gyro_bias_rad_s = 0.010 * kDegree;
  double accel_noise_m_s2 = 1.1e-4;
  double accel_bias_m_s2 = 2.94e-3;
  double gnss_horizontal_m = 2.0 / 1.1774;  // 2 m CEP.
  double gnss_velocity_m_s = 0.05;
  double baro_pa = 8.0;
  double magnetometer_nt = 15.0;
  double pitot_pa = 1.0;
  double radar_min_height_m = 0.5;
  double radar_max_height_m = 50.0;
  int gnss_cycles = 4;  // 10 Hz
  int slow_cycles = 2;  // 20 Hz: barometer, magnetometer, pitot.

  constexpr bool RadarReads(double height_m) const noexcept {
    return height_m >= radar_min_height_m && height_m <= radar_max_height_m;
  }
};
inline constexpr SensorSpecs kSensors{};

constexpr double RadarSigmaM(double height_m) noexcept {
  return height_m < 1.0 ? 0.06 : 0.04;
}

// WMM2025 (NOAA/BGS, WMM_2025.COF via pygeomag 1.1.0) at 37.4611° N,
// 122.1150° W, 2 m, epoch 2026.89: declination 12.71° E, inclination 60.84°.
inline const Eigen::Vector3d kMagneticFieldNedNt(22426.3, 5058.2, 41205.2);

}  // namespace glidepath::fsw
