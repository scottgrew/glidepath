// Position and velocity from IMU acceleration, GNSS fixes and altitude: a
// linear Kalman filter in a local north/east/down frame. The dynamics, the
// noise and every measurement act on one axis at a time, so the six-state
// filter is exactly three independent two-state filters.
#pragma once
#include "fsw/geodesy.hpp"
#include "fsw/sensors.hpp"

#include <Eigen/Core>
#include <array>
#include <cstddef>

namespace glidepath::fsw {

struct Measurement {
  double value;
  double sigma;
};

struct AxisFilter {
  // Corrects with a direct measurement of x(index).
  void Correct(Eigen::Index index, const Measurement& measured) noexcept {
    const Eigen::Vector2d column = P.col(index);
    const double variance = column(index) + measured.sigma * measured.sigma;
    x += column * ((measured.value - x(index)) / variance);
    P -= column * column.transpose() / variance;
  }

  Eigen::Vector2d x{Eigen::Vector2d::Zero()};  // Position, velocity (m, m/s).
  Eigen::Matrix2d P{Eigen::Matrix2d::Zero()};
};

struct NavFilter {
  // Starts at the fix (the local origin) and the altitude, with its velocity.
  NavFilter(const GnssSample& fix, const Measurement& altitude_m) noexcept
      : frame(fix.position), origin_altitude_m(altitude_m.value) {
    const double horizontal = kSensors.gnss_horizontal_m;
    const std::array sigma{horizontal, horizontal, altitude_m.sigma};
    for (std::size_t i = 0; i < axes.size(); ++i) {
      axes.at(i).x(1) = fix.velocity_ned_m_s(static_cast<Eigen::Index>(i));
      axes.at(i).P = Eigen::Vector2d(sigma.at(i), kSensors.gnss_velocity_m_s)
                         .cwiseAbs2()
                         .asDiagonal();
    }
  }

  // Constant-acceleration step. The process noise is an acceleration error of
  // 0.5 m/s^2 (1 sigma): mostly gravity leaking through small attitude errors.
  void Predict(const Eigen::Vector3d& accel_ned_m_s2, double dt_s) noexcept {
    constexpr double kAccelSigma = 0.5;
    const Eigen::Matrix2d f{{1.0, dt_s}, {0.0, 1.0}};
    const Eigen::Vector2d g(0.5 * dt_s * dt_s, dt_s);
    const Eigen::Matrix2d q = kAccelSigma * kAccelSigma * g * g.transpose();
    for (Eigen::Index i = 0; AxisFilter& axis : axes) {
      axis.x = f * axis.x + g * accel_ned_m_s2(i++);
      axis.P = f * axis.P * f.transpose() + q;
    }
  }

  void CorrectGnss(const GnssSample& fix) noexcept {
    const Eigen::Vector2d local = frame.ToLocal(fix.position);
    axes[0].Correct(0,
                    {.value = local.x(), .sigma = kSensors.gnss_horizontal_m});
    axes[1].Correct(0,
                    {.value = local.y(), .sigma = kSensors.gnss_horizontal_m});
    for (Eigen::Index i = 0; AxisFilter& axis : axes) {
      axis.Correct(1, {.value = fix.velocity_ned_m_s(i++),
                       .sigma = kSensors.gnss_velocity_m_s});
    }
  }

  void CorrectAltitude(const Measurement& altitude_m) noexcept {
    axes[2].Correct(0, {.value = origin_altitude_m - altitude_m.value,
                        .sigma = altitude_m.sigma});
  }

  GeoPoint Position() const noexcept {
    return frame.ToGeo({axes[0].x(0), axes[1].x(0)});
  }
  double Altitude() const noexcept { return origin_altitude_m - axes[2].x(0); }

  LocalFrame frame;
  double origin_altitude_m;  // The down axis is zero here.
  std::array<AxisFilter, 3> axes;
};

}  // namespace glidepath::fsw
