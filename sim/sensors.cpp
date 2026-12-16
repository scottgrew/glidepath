#include "sim/sensors.hpp"

#include "fsw/atmosphere.hpp"
#include "fsw/attitude.hpp"
#include "fsw/geodesy.hpp"
#include "fsw/sensors.hpp"
#include "fsw/types.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>

namespace glidepath::sim {

using fsw::kSensors;

double SensorModel::Noise(double sigma) {
  const auto uniform = [this] {
    constexpr std::uint64_t kMask = 0x001FFFFFFFFFFFFFULL;
    return std::min(
        static_cast<double>(rng_() & kMask) / static_cast<double>(kMask),
        1.0 - 1.0e-15);
  };
  const double radius = std::sqrt(-2.0 * std::log(uniform()));
  return radius * std::cos(2.0 * std::numbers::pi * uniform()) * sigma;
}

Eigen::Vector3d SensorModel::Noise3(double sigma) {
  const double x = Noise(sigma);
  const double y = Noise(sigma);
  return {x, y, Noise(sigma)};
}

SensorModel::SensorModel(std::uint64_t seed)
    : rng_(seed),
      gyro_bias_(Noise3(kSensors.gyro_bias_rad_s)),
      accel_bias_(Noise3(kSensors.accel_bias_m_s2)) {}

fsw::SensorFrame SensorModel::Sample(
    const fsw::VehicleState& truth,
    const Eigen::Vector3d& specific_force_m_s2) {
  const std::int64_t cycle = cycle_++;
  fsw::SensorFrame frame{.time_s = truth.time_s,
                         .main_gear_on_ground = truth.main_gear_on_ground,
                         .nose_gear_on_ground = truth.nose_gear_on_ground};
  if (!fsw::AllFinite(fsw::kStateFields, truth)) {
    return frame;
  }

  const Eigen::Vector3d rates(truth.roll_rate_rad_s, truth.pitch_rate_rad_s,
                              truth.yaw_rate_rad_s);
  frame.imu = {
      .gyro_rad_s = rates + gyro_bias_ + Noise3(kSensors.gyro_noise_rad_s),
      .accel_m_s2 = specific_force_m_s2 + accel_bias_ +
                    Noise3(kSensors.accel_noise_m_s2)};
  if (cycle % kSensors.gnss_cycles == 0) {
    const double north = Noise(kSensors.gnss_horizontal_m);
    const double east = Noise(kSensors.gnss_horizontal_m);
    const Eigen::Vector3d velocity(truth.north_velocity_m_s,
                                   truth.east_velocity_m_s,
                                   -truth.climb_rate_m_s);
    frame.gnss = {
        .position =
            fsw::LocalFrame(fsw::PositionOf(truth)).ToGeo({north, east}),
        .velocity_ned_m_s = velocity + Noise3(kSensors.gnss_velocity_m_s)};
  }
  if (cycle % kSensors.slow_cycles == 0) {
    frame.baro_pa =
        fsw::IsaPressurePa(truth.altitude_m) + Noise(kSensors.baro_pa);
    const Eigen::Quaterniond body_to_ned =
        fsw::FromEuler({.roll_rad = truth.roll_rad,
                        .pitch_rad = truth.pitch_rad,
                        .heading_rad = truth.heading_rad});
    frame.mag_nt = body_to_ned.conjugate() * fsw::kMagneticFieldNedNt +
                   Noise3(kSensors.magnetometer_nt);
    frame.pitot_pa = 0.5 * fsw::kSeaLevelDensityKgM3 *
                         truth.calibrated_airspeed_m_s *
                         truth.calibrated_airspeed_m_s +
                     Noise(kSensors.pitot_pa);
  }
  const double height = truth.height_above_ground_m;
  if (kSensors.RadarReads(height)) {
    frame.radar_m = height + Noise(fsw::RadarSigmaM(height));
  }
  return frame;
}

}  // namespace glidepath::sim
