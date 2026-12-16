// Guardrails for the linear position/velocity Kalman filter.
#include "fsw/geodesy.hpp"
#include "fsw/nav_filter.hpp"
#include "fsw/sensors.hpp"

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <cstddef>

constexpr double kDt = 1.0 / 40.0;
constexpr GeoPoint kOrigin{.latitude_rad = 0.6538, .longitude_rad = -2.1313};

static GnssSample Fix(const Eigen::Vector2d& at,
                      const Eigen::Vector3d& velocity) {
  return {.position = LocalFrame(kOrigin).ToGeo(at),
          .velocity_ned_m_s = velocity};
}

static NavFilter Started(const Eigen::Vector3d& velocity,
                         const double altitude_m) {
  return {Fix({0.0, 0.0}, velocity), {.value = altitude_m, .sigma = 2.0}};
}

// Positions (index 0) or velocities (index 1) of the three axes.
static Eigen::Vector3d States(const NavFilter& filter,
                              const Eigen::Index index) {
  return {filter.axes[0].x(index), filter.axes[1].x(index),
          filter.axes[2].x(index)};
}

static bool Symmetric(const NavFilter& filter) {
  return std::ranges::all_of(filter.axes, [](const AxisFilter& axis) {
    return std::abs(axis.P(0, 1) - axis.P(1, 0)) < 1e-9;
  });
}

TEST_CASE("nav: init starts at the fix with the GNSS velocity") {
  const NavFilter filter = Started({30.0, 1.0, -2.0}, 120.0);
  CHECK(std::abs(filter.Position().latitude_rad - kOrigin.latitude_rad) <
        1e-12);
  CHECK(std::abs(filter.Position().longitude_rad - kOrigin.longitude_rad) <
        1e-12);
  CHECK(filter.Altitude() == 120.0);
  CHECK(States(filter, 0).norm() < 1e-9);
  CHECK((States(filter, 1) - Eigen::Vector3d(30.0, 1.0, -2.0)).norm() < 1e-12);
  const double h = kSensors.gnss_horizontal_m;
  const double v = kSensors.gnss_velocity_m_s;
  CHECK(std::abs(filter.axes[0].P(0, 0) - h * h) < 1e-12);
  CHECK(std::abs(filter.axes[1].P(0, 0) - h * h) < 1e-12);
  CHECK(filter.axes[2].P(0, 0) == 4.0);
  for (const AxisFilter& axis : filter.axes) {
    CHECK(std::abs(axis.P(1, 1) - v * v) < 1e-12);
    CHECK(axis.P(0, 1) == 0.0);
    CHECK(axis.P(1, 0) == 0.0);
  }
}

// Runs the textbook six-state filter (full matrices, Joseph form) beside the
// three two-state filters on the same inputs.
TEST_CASE("nav: the three axis filters equal one six-state Kalman filter") {
  using Matrix6 = Eigen::Matrix<double, 6, 6>;
  using Vector6 = Eigen::Matrix<double, 6, 1>;
  const double h = kSensors.gnss_horizontal_m;
  const double v = kSensors.gnss_velocity_m_s;
  NavFilter filter = Started({30.0, 1.0, -2.0}, 120.0);
  Vector6 x;
  x << 0.0, 0.0, 0.0, 30.0, 1.0, -2.0;
  Vector6 p0;
  p0 << h * h, h * h, 4.0, v * v, v * v, v * v;
  Matrix6 p = p0.asDiagonal();
  Matrix6 f = Matrix6::Identity();
  f.topRightCorner<3, 3>() = kDt * Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, 6, 3> g;
  g << 0.5 * kDt * kDt * Eigen::Matrix3d::Identity(),
      kDt * Eigen::Matrix3d::Identity();
  const auto correct = [&](const auto& rows, const auto& z, const auto& r) {
    const auto s = (rows * p * rows.transpose() + r).eval();
    const auto k = (p * rows.transpose() * s.inverse()).eval();
    x += k * (z - rows * x);
    const Matrix6 i_kh = Matrix6::Identity() - k * rows;
    p = i_kh * p * i_kh.transpose() + k * r * k.transpose();
  };

  for (int step = 1; step <= 2000; ++step) {
    const double t = step * kDt;
    const Eigen::Vector3d accel(std::sin(t), 0.3 * std::cos(2.0 * t), -0.1);
    filter.Predict(accel, kDt);
    x = f * x + g * accel;
    p = f * p * f.transpose() + 0.25 * g * g.transpose();
    if (step % 4 == 0) {
      const GnssSample fix = Fix({30.0 * t, t + std::sin(t)}, {30.0, 1.5, 0.2});
      filter.CorrectGnss(fix);
      Eigen::Matrix<double, 5, 6> rows = Eigen::Matrix<double, 5, 6>::Zero();
      rows(0, 0) = rows(1, 1) = rows(2, 3) = rows(3, 4) = rows(4, 5) = 1.0;
      Eigen::Matrix<double, 5, 1> z;
      z << LocalFrame(kOrigin).ToLocal(fix.position), fix.velocity_ned_m_s;
      Eigen::Matrix<double, 5, 1> r;
      r << h * h, h * h, v * v, v * v, v * v;
      correct(rows, z, Eigen::Matrix<double, 5, 5>(r.asDiagonal()));
    }
    if (step % 2 == 0) {
      filter.CorrectAltitude({.value = 118.0, .sigma = 0.7});
      Eigen::Matrix<double, 1, 6> rows = Eigen::Matrix<double, 1, 6>::Zero();
      rows(0, 2) = 1.0;
      correct(rows, Eigen::Matrix<double, 1, 1>(120.0 - 118.0),
              Eigen::Matrix<double, 1, 1>(0.49));
    }
    Vector6 axes_x;
    axes_x << States(filter, 0), States(filter, 1);
    REQUIRE((axes_x - x).norm() < 1e-9);
  }
  for (Eigen::Index i = 0; i < 3; ++i) {
    const Eigen::Matrix2d& axis = filter.axes.at(static_cast<std::size_t>(i)).P;
    CHECK(std::abs(axis(0, 0) - p(i, i)) < 1e-10);
    CHECK(std::abs(axis(0, 1) - p(i, i + 3)) < 1e-10);
    CHECK(std::abs(axis(1, 1) - p(i + 3, i + 3)) < 1e-10);
  }
}

TEST_CASE("nav: predict integrates a constant acceleration and grows P") {
  NavFilter filter = Started(Eigen::Vector3d::Zero(), 100.0);
  const NavFilter before = filter;
  const Eigen::Vector3d accel(1.0, -0.5, 0.2);
  for (int step = 0; step < 40; ++step) {
    filter.Predict(accel, kDt);
  }
  CHECK((States(filter, 0) - 0.5 * accel).norm() < 1e-9);
  CHECK((States(filter, 1) - accel).norm() < 1e-9);
  for (std::size_t i = 0; i < 3; ++i) {
    CHECK(filter.axes.at(i).P.trace() > before.axes.at(i).P.trace());
  }
  CHECK(Symmetric(filter));
}

TEST_CASE("nav: repeated fixes pull a stationary filter onto the fix") {
  NavFilter filter = Started(Eigen::Vector3d::Zero(), 100.0);
  const GnssSample fix = Fix({10.0, -5.0}, Eigen::Vector3d::Zero());
  for (int step = 1; step <= static_cast<int>(30.0 / kDt); ++step) {
    filter.Predict(Eigen::Vector3d::Zero(), kDt);
    if (step % 4 == 0) {
      filter.CorrectGnss(fix);
    }
  }
  CHECK(std::abs(filter.axes[0].x(0) - 10.0) < 0.05);
  CHECK(std::abs(filter.axes[1].x(0) + 5.0) < 0.05);
  const double h = kSensors.gnss_horizontal_m;
  CHECK(filter.axes[0].P(0, 0) < h * h);
  CHECK(Symmetric(filter));
}

TEST_CASE("nav: tracks constant velocity from fixes") {
  const Eigen::Vector3d velocity(30.0, 1.0, 0.0);
  NavFilter filter = Started(velocity, 300.0);
  for (int step = 1; step <= static_cast<int>(60.0 / kDt); ++step) {
    filter.Predict(Eigen::Vector3d::Zero(), kDt);
    if (step % 4 == 0) {
      filter.CorrectGnss(Fix(velocity.head<2>() * (step * kDt), velocity));
    }
  }
  const Eigen::Vector2d at = LocalFrame(kOrigin).ToLocal(filter.Position());
  CHECK(std::abs(at.x() - 30.0 * 60.0) < 0.1);
  CHECK(std::abs(at.y() - 60.0) < 0.1);
  CHECK((States(filter, 1) - velocity).norm() < 0.01);
}

TEST_CASE("nav: horizontal uncertainty grows while only altitude is seen") {
  NavFilter filter = Started({20.0, 0.0, 0.0}, 100.0);
  double last = filter.axes[0].P(0, 0);
  for (int step = 0; step < static_cast<int>(10.0 / kDt); ++step) {
    filter.Predict(Eigen::Vector3d::Zero(), kDt);
    filter.CorrectAltitude({.value = 100.0, .sigma = 1.0});
    REQUIRE(filter.axes[0].P(0, 0) > last);
    last = filter.axes[0].P(0, 0);
  }
}

TEST_CASE("nav: altitude corrections pull the altitude") {
  NavFilter filter = Started(Eigen::Vector3d::Zero(), 100.0);
  for (int step = 0; step < 400; ++step) {
    filter.Predict(Eigen::Vector3d::Zero(), kDt);
    filter.CorrectAltitude({.value = 110.0, .sigma = 0.5});
  }
  CHECK(std::abs(filter.Altitude() - 110.0) < 0.05);
  CHECK(std::abs(filter.axes[2].x(0) + 10.0) < 0.05);
  CHECK(Symmetric(filter));
}
