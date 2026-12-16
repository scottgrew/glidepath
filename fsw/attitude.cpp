#include "fsw/attitude.hpp"

#include "fsw/geodesy.hpp"
#include "fsw/sensors.hpp"
#include "fsw/units.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <optional>

namespace glidepath::fsw {
namespace {

constexpr double kAccelPull = 0.1;   // 1/s, toward the gravity direction.
constexpr double kMagPull = 0.1;     // 1/s, toward the magnetic heading.
constexpr double kBiasGain = 0.002;  // 1/s^2, gyro bias integral.

bool WithinG(double force_m_s2, double min_g, double max_g) noexcept {
  return force_m_s2 >= min_g * kGravity && force_m_s2 <= max_g * kGravity;
}

}  // namespace

Eigen::Quaterniond FromEuler(const EulerAngles& angles) noexcept {
  return Eigen::AngleAxisd(angles.heading_rad, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(angles.pitch_rad, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(angles.roll_rad, Eigen::Vector3d::UnitX());
}

std::optional<AttitudeFilter> StartAttitude(
    const ImuSample& imu, const Eigen::Vector3d& mag) noexcept {
  const Eigen::Vector3d& f = imu.accel_m_s2;
  if (!WithinG(f.norm(), 0.5, 1.5)) {
    return std::nullopt;
  }
  EulerAngles angles{.roll_rad = std::atan2(-f.y(), -f.z()),
                     .pitch_rad = std::atan2(f.x(), std::hypot(f.y(), f.z())),
                     .heading_rad = 0.0};
  const Eigen::Vector3d level = FromEuler(angles) * mag;
  angles.heading_rad =
      std::atan2(kMagneticFieldNedNt.y(), kMagneticFieldNedNt.x()) -
      std::atan2(level.y(), level.x());
  return AttitudeFilter{.attitude = FromEuler(angles)};
}

void AttitudeFilter::Update(const ImuSample& imu,
                            const std::optional<Eigen::Vector3d>& mag,
                            const Eigen::Vector3d& accel_ned_m_s2,
                            double dt_s) noexcept {
  const Eigen::Matrix3d body_to_ned = attitude.toRotationMatrix();
  const Eigen::Vector3d down = body_to_ned.row(2);  // In body axes.

  // Both errors are rotations, in body axes, from the predicted direction to
  // the measured one.
  Eigen::Vector3d gravity_error = Eigen::Vector3d::Zero();
  const Eigen::Vector3d up =
      imu.accel_m_s2 - body_to_ned.transpose() * accel_ned_m_s2;
  const double force = up.norm();
  if (WithinG(force, 0.8, 1.2)) {
    gravity_error = down.cross(up) / force;
  }
  Eigen::Vector3d heading_error = Eigen::Vector3d::Zero();
  if (mag) {
    const Eigen::Vector2d measured = (body_to_ned * *mag).head<2>();
    const Eigen::Vector2d field = kMagneticFieldNedNt.head<2>();
    const double product = measured.norm() * field.norm();
    if (product > 0.0) {
      heading_error = Cross(measured, field) / product * down;
    }
  }

  const Eigen::Vector3d rotation =
      (imu.gyro_rad_s - gyro_bias_rad_s + kAccelPull * gravity_error +
       kMagPull * heading_error) *
      dt_s;
  gyro_bias_rad_s -= kBiasGain * dt_s * (gravity_error + heading_error);
  const double angle = rotation.norm();
  if (angle > 0.0) {
    attitude =
        (attitude * Eigen::AngleAxisd(angle, rotation / angle)).normalized();
  }
}

}  // namespace glidepath::fsw
