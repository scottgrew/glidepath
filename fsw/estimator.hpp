// Per-cycle navigation estimate from sensor frames: the Mahony attitude
// filter and the linear position/velocity Kalman filter.
#pragma once
#include "fsw/attitude.hpp"
#include "fsw/nav_filter.hpp"
#include "fsw/sensors.hpp"
#include "fsw/types.hpp"

#include <Eigen/Core>
#include <optional>

namespace glidepath::fsw {

// A longer gap between frames restarts the filters.
inline constexpr double kMaxPredictGapS = 0.5;

struct Estimator {
  // Both filters start together on the first frame with an IMU, magnetometer,
  // GNSS and barometer sample. nullopt before that, before the first pitot
  // sample, and after a frame without an IMU sample or with a bad time step,
  // which resets them.
  std::optional<VehicleState> Update(const SensorFrame& frame) noexcept;

  struct Filters {
    void Step(const SensorFrame& frame, const ImuSample& imu,
              double terrain_m) noexcept;

    AttitudeFilter attitude;
    NavFilter nav;
    double time_s{};
    // The last fix, and the low-passed acceleration over the ground from
    // successive fixes.
    double fix_time_s{};
    Eigen::Vector3d fix_velocity_ned_m_s;
    Eigen::Vector3d accel_ned_m_s2{Eigen::Vector3d::Zero()};
  };

  double terrain_elevation_m{};
  std::optional<Filters> filters;
  std::optional<double> airspeed_m_s;  // From the last pitot sample.
};

}  // namespace glidepath::fsw
