// Attitude from the IMU and magnetometer: a Mahony complementary filter.
// The gyro is integrated and pulled toward the gravity direction (from the
// accelerometer, with the aircraft's own acceleration removed) and the
// magnetic heading.
#pragma once
#include "fsw/sensors.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <optional>

namespace glidepath::fsw {

struct EulerAngles {
  double roll_rad;
  double pitch_rad;
  double heading_rad;
};

// Body-to-NED rotation.
Eigen::Quaterniond FromEuler(const EulerAngles& angles) noexcept;

struct AttitudeFilter {
  // One step of dt_s. accel_ned_m_s2, the aircraft's acceleration over the
  // ground (from GNSS velocity), is removed from the accelerometer. Without a
  // magnetometer sample only the heading correction is skipped.
  void Update(const ImuSample& imu, const std::optional<Eigen::Vector3d>& mag,
              const Eigen::Vector3d& accel_ned_m_s2, double dt_s) noexcept;

  Eigen::Quaterniond attitude;  // Body to NED.
  Eigen::Vector3d gyro_bias_rad_s{Eigen::Vector3d::Zero()};
};

// Roll and pitch from the accelerometer, heading from the tilt-compensated
// magnetometer and the field's declination. nullopt when the specific force
// is outside 0.5 g to 1.5 g.
std::optional<AttitudeFilter> StartAttitude(
    const ImuSample& imu, const Eigen::Vector3d& mag) noexcept;

}  // namespace glidepath::fsw
