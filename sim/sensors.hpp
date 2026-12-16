// Stochastic sensor model, sampled at the flight-software rate.
#pragma once
#include "fsw/sensors.hpp"
#include "fsw/types.hpp"

#include <Eigen/Core>
#include <cstdint>
#include <random>

namespace glidepath::sim {

class SensorModel {
 public:
  // Draws the IMU biases, constant for the run.
  explicit SensorModel(std::uint64_t seed);

  // The next cycle's frame; a truth that is not finite gives no samples.
  fsw::SensorFrame Sample(const fsw::VehicleState& truth,
                          const Eigen::Vector3d& specific_force_m_s2);

  const Eigen::Vector3d& gyro_bias_rad_s() const { return gyro_bias_; }
  const Eigen::Vector3d& accel_bias_m_s2() const { return accel_bias_; }

 private:
  double Noise(double sigma);
  Eigen::Vector3d Noise3(double sigma);

  std::mt19937_64 rng_;
  Eigen::Vector3d gyro_bias_;
  Eigen::Vector3d accel_bias_;
  std::int64_t cycle_ = 0;
};

}  // namespace glidepath::sim
