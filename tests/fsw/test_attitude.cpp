// Guardrails for the Mahony attitude filter on noiseless synthetic motion.
#include "fsw/attitude.hpp"
#include "fsw/sensors.hpp"
#include "fsw/units.hpp"
#include "tests/support.hpp"

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <numbers>
#include <optional>

namespace glidepath::fsw {

namespace {

constexpr double kDt = 1.0 / 40.0;

struct Euler {
  double roll;
  double pitch;
  double yaw;
};

Eigen::Matrix3d BodyToNed(const Euler& e) {
  return (Eigen::AngleAxisd(e.yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(e.pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(e.roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

Euler EulerOf(const Eigen::Quaterniond& q) {
  const Eigen::Matrix3d r = q.normalized().toRotationMatrix();
  return {.roll = std::atan2(r(2, 1), r(2, 2)),
          .pitch = -std::asin(r(2, 0)),
          .yaw = std::atan2(r(1, 0), r(0, 0))};
}

double Wrap(const double angle) {
  return std::remainder(angle, 2.0 * std::numbers::pi);
}

// Specific force a - g in body axes for NED acceleration a_ned.
ImuSample Imu(const Euler& truth, const Eigen::Vector3d& accel_ned,
              const Eigen::Vector3d& gyro_body) {
  const Eigen::Matrix3d r = BodyToNed(truth);
  const Eigen::Vector3d force =
      r.transpose() * (accel_ned - Eigen::Vector3d(0.0, 0.0, kGravity));
  return {.gyro_rad_s = gyro_body, .accel_m_s2 = force};
}

Eigen::Vector3d Mag(const Euler& truth) {
  return BodyToNed(truth).transpose() * kMagneticFieldNedNt;
}

AttitudeFilter FilterAt(const Euler& e) {
  return {.attitude = Eigen::Quaterniond(BodyToNed(e))};
}

}  // namespace

TEST_CASE("attitude: init recovers a level, north-facing attitude") {
  const Euler truth{.roll = 0.0, .pitch = 0.0, .yaw = 0.0};
  const std::optional<AttitudeFilter> filter = StartAttitude(
      Imu(truth, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()), Mag(truth));
  REQUIRE(filter.has_value());
  const Euler e = EulerOf(filter->attitude);
  CHECK(std::abs(e.roll) < 1e-9);
  CHECK(std::abs(e.pitch) < 1e-9);
  CHECK(std::abs(Wrap(e.yaw)) < 1e-9);
  CHECK(filter->gyro_bias_rad_s.norm() == 0.0);
}

TEST_CASE("attitude: init recovers roll, pitch and heading with declination") {
  const Euler truth{.roll = 10.0 * test::kDegree,
                    .pitch = 5.0 * test::kDegree,
                    .yaw = 250.0 * test::kDegree};
  const std::optional<AttitudeFilter> filter = StartAttitude(
      Imu(truth, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()), Mag(truth));
  REQUIRE(filter.has_value());
  const Euler e = EulerOf(filter->attitude);
  CHECK(std::abs(e.roll - truth.roll) < 1e-6);
  CHECK(std::abs(e.pitch - truth.pitch) < 1e-6);
  CHECK(std::abs(Wrap(e.yaw - truth.yaw)) < 1e-6);
}

TEST_CASE("attitude: init rejects a bad specific force") {
  const Euler level{.roll = 0.0, .pitch = 0.0, .yaw = 0.0};
  for (const double force : {std::nan(""), -0.3 * kGravity, -2.0 * kGravity}) {
    INFO("specific force " << force);
    const ImuSample imu{.gyro_rad_s = Eigen::Vector3d::Zero(),
                        .accel_m_s2 = {0.0, 0.0, force}};
    CHECK_FALSE(StartAttitude(imu, Mag(level)).has_value());
  }
}

TEST_CASE(
    "attitude: stationary with a gyro bias holds attitude and learns it") {
  const Euler truth{.roll = 0.0, .pitch = 0.0, .yaw = 40.0 * test::kDegree};
  // Five times the simulated gyro bias sigma (0.01 deg/s) per axis.
  const Eigen::Vector3d bias(0.05 * test::kDegree, -0.04 * test::kDegree,
                             0.03 * test::kDegree);
  AttitudeFilter filter = FilterAt(truth);
  for (int step = 0; step < static_cast<int>(300.0 / kDt); ++step) {
    filter.Update(Imu(truth, Eigen::Vector3d::Zero(), bias), Mag(truth),
                  Eigen::Vector3d::Zero(), kDt);
    const Euler e = EulerOf(filter.attitude);
    REQUIRE(std::abs(e.roll - truth.roll) < 0.5 * test::kDegree);
    REQUIRE(std::abs(e.pitch - truth.pitch) < 0.5 * test::kDegree);
    REQUIRE(std::abs(Wrap(e.yaw - truth.yaw)) < 1.5 * test::kDegree);
  }
  CHECK((filter.gyro_bias_rad_s - bias).cwiseAbs().maxCoeff() <
        0.005 * test::kDegree);
}

TEST_CASE(
    "attitude: a 30 degree coordinated turn keeps roll within 2 degrees") {
  constexpr double kSpeed = 40.0;
  const double roll = 30.0 * test::kDegree;
  const double turn_rate = kGravity * std::tan(roll) / kSpeed;
  const Eigen::Vector3d gyro(0.0, turn_rate * std::sin(roll),
                             turn_rate * std::cos(roll));
  AttitudeFilter filter = FilterAt({.roll = roll, .pitch = 0.0, .yaw = 0.0});
  for (int step = 1; step <= static_cast<int>(60.0 / kDt); ++step) {
    const double yaw = turn_rate * step * kDt;
    const Euler truth{.roll = roll, .pitch = 0.0, .yaw = yaw};
    const Eigen::Vector3d accel(-kSpeed * turn_rate * std::sin(yaw),
                                kSpeed * turn_rate * std::cos(yaw), 0.0);
    filter.Update(Imu(truth, accel, gyro), Mag(truth), accel, kDt);
    const Euler e = EulerOf(filter.attitude);
    REQUIRE(std::abs(e.roll - truth.roll) < 2.0 * test::kDegree);
    REQUIRE(std::abs(e.pitch - truth.pitch) < 2.0 * test::kDegree);
    REQUIRE(std::abs(Wrap(e.yaw - truth.yaw)) < 3.0 * test::kDegree);
  }
}

TEST_CASE("attitude: an unusable magnetometer skips only the heading pull") {
  const Euler truth{.roll = 0.0, .pitch = 0.0, .yaw = 0.0};
  AttitudeFilter filter =
      FilterAt({.roll = 0.0, .pitch = 0.0, .yaw = 20.0 * test::kDegree});
  const ImuSample imu =
      Imu(truth, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  for (int step = 0; step < static_cast<int>(30.0 / kDt); ++step) {
    filter.Update(imu, std::nullopt, Eigen::Vector3d::Zero(), kDt);
  }
  CHECK(std::abs(Wrap(EulerOf(filter.attitude).yaw) - 20.0 * test::kDegree) <
        0.5 * test::kDegree);
  for (int step = 0; step < static_cast<int>(120.0 / kDt); ++step) {
    filter.Update(imu, Mag(truth), Eigen::Vector3d::Zero(), kDt);
  }
  CHECK(std::abs(Wrap(EulerOf(filter.attitude).yaw)) < 1.0 * test::kDegree);
}

TEST_CASE("attitude: specific force outside 0.8 g to 1.2 g is not used") {
  const Euler truth{.roll = 0.0, .pitch = 0.0, .yaw = 0.0};
  AttitudeFilter filter = FilterAt(truth);
  // 1.5 g along a direction 20 degrees off vertical, with no rotation.
  const ImuSample pull{
      .gyro_rad_s = {0.0, 0.0, 0.0},
      .accel_m_s2 = {0.0, 1.5 * kGravity * std::sin(20.0 * test::kDegree),
                     -1.5 * kGravity * std::cos(20.0 * test::kDegree)}};
  for (int step = 0; step < static_cast<int>(10.0 / kDt); ++step) {
    filter.Update(pull, Mag(truth), Eigen::Vector3d::Zero(), kDt);
  }
  CHECK(std::abs(EulerOf(filter.attitude).roll) < 0.1 * test::kDegree);
}

}  // namespace glidepath::fsw