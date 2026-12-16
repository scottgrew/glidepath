// Guardrails for the navigation estimator and atmosphere helpers.
#include "fsw/atmosphere.hpp"
#include "fsw/estimator.hpp"
#include "fsw/runway.hpp"
#include "fsw/sensors.hpp"
#include "fsw/types.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <functional>
#include <numbers>
#include <optional>
#include <vector>

namespace glidepath::fsw {

namespace {

constexpr double kPeriodS = 1.0 / kControlRateHz;

Estimator Started() {
  return {.terrain_elevation_m = kPaloAlto31.elevation_m};
}

SensorFrame FullFrame(const double time_s) {
  return {.time_s = time_s,
          .imu = {{.gyro_rad_s = {0.0, 0.0, 0.0},
                   .accel_m_s2 = {0.0, 0.0, -9.80665}}},
          .gnss = {{.position = {.latitude_rad = 0.7, .longitude_rad = -1.3},
                    .velocity_ned_m_s = {30.0, 1.0, -2.0}}},
          .baro_pa = IsaPressurePa(500.0),
          .mag_nt = {{20000.0, 4000.0, 35000.0}},
          .pitot_pa = 551.25,
          .radar_m = 20.0};
}

// Runs `cycles` cycles of FullFrame from t = 0 with the radar height given.
VehicleState RunWithRadar(const std::optional<double> height_m,
                          const int cycles) {
  Estimator estimator = Started();
  std::optional<VehicleState> last;
  for (int cycle = 0; cycle < cycles; ++cycle) {
    SensorFrame frame = FullFrame(cycle * kPeriodS);
    if (cycle != 0) frame.gnss.reset();
    frame.baro_pa = IsaPressurePa(kPaloAlto31.elevation_m + 25.0);
    frame.radar_m = height_m;
    last = estimator.Update(frame);
  }
  REQUIRE(last.has_value());
  return *last;
}

}  // namespace

TEST_CASE("estimator: ISA pressure altitude and density match the oracle") {
  CHECK(IsaPressurePa(0.0) == Catch::Approx(101325.0).margin(0.1));
  CHECK(IsaPressurePa(1000.0) == Catch::Approx(89874.6).margin(0.5));
  CHECK(IsaPressurePa(11000.0) == Catch::Approx(22632.1).margin(0.5));
  CHECK(IsaDensityKgM3(IsaPressurePa(0.0), 0.0) ==
        Catch::Approx(1.225).margin(1e-3));
  CHECK(IsaDensityKgM3(IsaPressurePa(11000.0), 11000.0) ==
        Catch::Approx(0.3639).margin(1e-3));

  const double altitude_m = 2345.0;
  const double pressure = IsaPressurePa(altitude_m);
  CHECK(IsaAltitudeM(pressure) == Catch::Approx(altitude_m).margin(1e-6));
}

TEST_CASE("estimator: the first full frame starts both filters and publishes") {
  Estimator estimator = Started();
  const std::optional<VehicleState> state = estimator.Update(FullFrame(0.0));
  REQUIRE(state.has_value());
  CHECK(estimator.filters.has_value());
  CHECK(state->calibrated_airspeed_m_s == Catch::Approx(30.0).margin(1e-6));
  CHECK(state->altitude_m == Catch::Approx(500.0).margin(1e-6));
  CHECK(state->height_above_ground_m ==
        Catch::Approx(500.0 - kPaloAlto31.elevation_m).margin(1e-6));
  CHECK(state->latitude_rad == Catch::Approx(0.7).margin(1e-12));
  CHECK(state->longitude_rad == Catch::Approx(-1.3).margin(1e-12));
  CHECK(state->north_velocity_m_s == Catch::Approx(30.0).margin(1e-9));
  CHECK(state->climb_rate_m_s == Catch::Approx(2.0).margin(1e-9));
  CHECK(std::abs(state->roll_rad) < 1e-9);
  CHECK(std::abs(state->pitch_rad) < 1e-9);
  CHECK(state->heading_rad >= 0.0);
  CHECK(state->heading_rad < 2.0 * std::numbers::pi);
}

TEST_CASE("estimator: init waits for IMU, magnetometer, GNSS and baro") {
  const double nan = std::nan("");
  const std::vector<std::function<void(SensorFrame&)>> faults{
      [](SensorFrame& f) { f.imu.reset(); },
      [](SensorFrame& f) { f.mag_nt.reset(); },
      [](SensorFrame& f) { f.gnss.reset(); },
      [](SensorFrame& f) { f.baro_pa.reset(); },
      [=](SensorFrame& f) { f.imu->accel_m_s2.x() = nan; },
      [=](SensorFrame& f) { f.imu->gyro_rad_s.y() = nan; },
      [=](SensorFrame& f) { f.mag_nt->z() = nan; },
      [=](SensorFrame& f) { f.gnss->position.latitude_rad = nan; },
      [=](SensorFrame& f) { f.gnss->velocity_ned_m_s.x() = nan; },
      [=](SensorFrame& f) { f.baro_pa = nan; },
      [](SensorFrame& f) { f.baro_pa = -1.0; }};
  for (std::size_t i = 0; i < faults.size(); ++i) {
    INFO("fault " << i);
    Estimator estimator = Started();
    SensorFrame frame = FullFrame(0.0);
    faults[i](frame);
    CHECK(!estimator.Update(frame));
    CHECK(!estimator.filters);
  }
}

TEST_CASE("estimator: unusable samples in flight change nothing") {
  const double nan = std::nan("");
  SensorFrame quiet = FullFrame(kPeriodS);
  quiet.gnss.reset();
  quiet.baro_pa.reset();
  quiet.mag_nt.reset();
  quiet.pitot_pa.reset();
  quiet.radar_m.reset();
  for (const double pressure : {nan, -1.0, 0.0}) {
    INFO("pressure " << pressure);
    SensorFrame faulty = FullFrame(kPeriodS);
    faulty.gnss->position.longitude_rad = nan;
    faulty.baro_pa = pressure;
    faulty.mag_nt->x() = nan;
    faulty.pitot_pa = nan;
    faulty.radar_m = nan;
    Estimator a = Started();
    Estimator b = Started();
    a.Update(FullFrame(0.0));
    b.Update(FullFrame(0.0));
    const std::optional<VehicleState> expected = a.Update(quiet);
    REQUIRE(expected.has_value());
    CHECK(b.Update(faulty) == expected);
  }
}

TEST_CASE("estimator: without a pitot reading there is no estimate") {
  Estimator estimator = Started();
  SensorFrame frame = FullFrame(0.0);
  frame.pitot_pa.reset();
  CHECK(!estimator.Update(frame));
  CHECK(estimator.filters.has_value());
  CHECK(estimator.Update(FullFrame(kPeriodS)));
}

TEST_CASE("estimator: GNSS absent 20 s keeps estimating and P_posN grows") {
  Estimator estimator = Started();
  SensorFrame frame = FullFrame(0.0);
  estimator.Update(frame);
  frame.gnss.reset();
  double previous_p = 0.0;
  for (int cycle = 0; cycle < static_cast<int>(20.0 / kPeriodS); ++cycle) {
    frame.time_s += kPeriodS;
    REQUIRE(estimator.Update(frame));
    const double p_pos_n = estimator.filters->nav.axes[0].P(0, 0);
    CHECK(p_pos_n > previous_p);
    previous_p = p_pos_n;
  }
}

TEST_CASE("estimator: IMU dropout invalidates then recovers") {
  Estimator estimator = Started();
  estimator.Update(FullFrame(0.0));
  SensorFrame dropped = FullFrame(kPeriodS);
  dropped.imu.reset();
  CHECK(!estimator.Update(dropped));
  CHECK(!estimator.filters);
  CHECK(estimator.Update(FullFrame(2.0 * kPeriodS)));
  CHECK(estimator.filters.has_value());
}

TEST_CASE("estimator: a gap over 0.5 s or a bad time resets the filters") {
  for (const double step_s :
       {kMaxPredictGapS + 0.05, 0.0, -kPeriodS, std::nan("")}) {
    INFO("step " << step_s);
    Estimator estimator = Started();
    estimator.Update(FullFrame(0.0));
    REQUIRE(estimator.filters.has_value());
    CHECK(!estimator.Update(FullFrame(step_s)));
    CHECK(!estimator.filters);
  }
}

TEST_CASE("estimator: radar heights outside 0.5 to 50 m are not used") {
  constexpr int kCycles = 200;
  const VehicleState no_radar = RunWithRadar(std::nullopt, kCycles);
  CHECK(RunWithRadar(60.0, kCycles).altitude_m == no_radar.altitude_m);
  CHECK(RunWithRadar(0.2, kCycles).altitude_m == no_radar.altitude_m);
  CHECK(no_radar.height_above_ground_m == Catch::Approx(25.0).margin(0.5));
  CHECK(RunWithRadar(20.0, kCycles).height_above_ground_m ==
        Catch::Approx(20.0).margin(0.1));
}

}  // namespace glidepath::fsw
