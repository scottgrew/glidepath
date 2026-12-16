#include "fsw/estimator.hpp"

#include "fsw/atmosphere.hpp"
#include "fsw/attitude.hpp"
#include "fsw/geodesy.hpp"
#include "fsw/nav_filter.hpp"
#include "fsw/sensors.hpp"
#include "fsw/types.hpp"
#include "fsw/units.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

namespace glidepath::fsw {
namespace {

bool Finite(double value) noexcept {
  return std::isfinite(value);
}
bool Finite(const Eigen::Vector3d& value) noexcept {
  return value.allFinite();
}
bool Finite(const ImuSample& imu) noexcept {
  return Finite(imu.gyro_rad_s) && Finite(imu.accel_m_s2);
}
bool Finite(const GnssSample& gnss) noexcept {
  return Finite(gnss.position.latitude_rad) &&
         Finite(gnss.position.longitude_rad) && Finite(gnss.velocity_ned_m_s);
}

// The sample, or empty when it holds a value that is not finite.
template <typename Sample>
std::optional<Sample> Usable(const std::optional<Sample>& sample) noexcept {
  return sample && Finite(*sample) ? sample : std::nullopt;
}

Measurement BaroAltitude(double pressure_pa) noexcept {
  const double altitude_m = IsaAltitudeM(pressure_pa);
  return {.value = altitude_m,
          .sigma = kSensors.baro_pa /
                   (IsaDensityKgM3(pressure_pa, altitude_m) * kGravity)};
}

std::optional<Estimator::Filters> Start(const SensorFrame& frame) noexcept {
  if (!frame.imu || !frame.mag_nt || !frame.gnss || !frame.baro_pa) {
    return std::nullopt;
  }
  const std::optional<AttitudeFilter> attitude =
      StartAttitude(*frame.imu, *frame.mag_nt);
  if (!attitude) {
    return std::nullopt;
  }
  return Estimator::Filters{
      .attitude = *attitude,
      .nav = NavFilter(*frame.gnss, BaroAltitude(*frame.baro_pa)),
      .time_s = frame.time_s,
      .fix_time_s = frame.time_s,
      .fix_velocity_ned_m_s = frame.gnss->velocity_ned_m_s};
}

}  // namespace

void Estimator::Filters::Step(const SensorFrame& frame, const ImuSample& imu,
                              double terrain_m) noexcept {
  const double dt_s = frame.time_s - time_s;
  time_s = frame.time_s;

  if (frame.gnss) {
    constexpr double kTimeConstantS = 0.5;
    constexpr double kMaxGapS = 1.0;
    const double gap_s = frame.time_s - fix_time_s;
    if (gap_s > kMaxGapS) {
      accel_ned_m_s2.setZero();
    } else {
      const Eigen::Vector3d raw =
          (frame.gnss->velocity_ned_m_s - fix_velocity_ned_m_s) / gap_s;
      accel_ned_m_s2 +=
          std::min(1.0, gap_s / kTimeConstantS) * (raw - accel_ned_m_s2);
    }
    fix_time_s = frame.time_s;
    fix_velocity_ned_m_s = frame.gnss->velocity_ned_m_s;
  }

  attitude.Update(imu, frame.mag_nt, accel_ned_m_s2, dt_s);
  nav.Predict(
      attitude.attitude * imu.accel_m_s2 + Eigen::Vector3d(0.0, 0.0, kGravity),
      dt_s);

  if (frame.gnss) {
    nav.CorrectGnss(*frame.gnss);
  }
  if (frame.baro_pa) {
    nav.CorrectAltitude(BaroAltitude(*frame.baro_pa));
  }
  if (frame.radar_m && kSensors.RadarReads(*frame.radar_m)) {
    nav.CorrectAltitude({.value = terrain_m + *frame.radar_m,
                         .sigma = RadarSigmaM(*frame.radar_m)});
  }
}

std::optional<VehicleState> Estimator::Update(
    const SensorFrame& raw_frame) noexcept {
  SensorFrame frame = raw_frame;
  frame.imu = Usable(frame.imu);
  frame.gnss = Usable(frame.gnss);
  frame.baro_pa = Usable(frame.baro_pa);
  frame.mag_nt = Usable(frame.mag_nt);
  if (frame.baro_pa <= 0.0) {  // No altitude has this pressure.
    frame.baro_pa.reset();
  }

  if (!filters) {
    filters = Start(frame);
  } else {
    const double dt_s = frame.time_s - filters->time_s;
    if (frame.imu && dt_s > 0.0 && dt_s <= kMaxPredictGapS) {
      filters->Step(frame, *frame.imu, terrain_elevation_m);
    } else {
      filters.reset();
    }
  }
  if (!filters || !frame.imu) {
    return std::nullopt;
  }
  if (const std::optional<double> pitot_pa = Usable(frame.pitot_pa)) {
    airspeed_m_s =
        std::sqrt(2.0 * std::max(*pitot_pa, 0.0) / kSeaLevelDensityKgM3);
  }
  if (!airspeed_m_s) {
    return std::nullopt;
  }

  const Eigen::Matrix3d r = filters->attitude.attitude.toRotationMatrix();
  const Eigen::Vector3d rates =
      frame.imu->gyro_rad_s - filters->attitude.gyro_bias_rad_s;
  const NavFilter& nav = filters->nav;
  const GeoPoint position = nav.Position();
  const double heading = std::atan2(r(1, 0), r(0, 0));
  return VehicleState{
      .time_s = frame.time_s,
      .latitude_rad = position.latitude_rad,
      .longitude_rad = position.longitude_rad,
      .altitude_m = nav.Altitude(),
      .roll_rad = std::atan2(r(2, 1), r(2, 2)),
      .pitch_rad = -std::asin(r(2, 0)),
      .heading_rad = heading < 0.0 ? heading + 2.0 * std::numbers::pi : heading,
      .roll_rate_rad_s = rates.x(),
      .pitch_rate_rad_s = rates.y(),
      .yaw_rate_rad_s = rates.z(),
      .calibrated_airspeed_m_s = *airspeed_m_s,
      .climb_rate_m_s = -nav.axes[2].x(1),
      .north_velocity_m_s = nav.axes[0].x(1),
      .east_velocity_m_s = nav.axes[1].x(1),
      .height_above_ground_m = nav.Altitude() - terrain_elevation_m,
      .main_gear_on_ground = frame.main_gear_on_ground,
      .nose_gear_on_ground = frame.nose_gear_on_ground};
}

}  // namespace glidepath::fsw
