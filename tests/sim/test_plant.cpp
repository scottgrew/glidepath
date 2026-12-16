// Guardrail for the JSBSim plant. Every threshold comes from the director's
// direct JSBSim v1.3.3 runs (raw FGFDMExec calls, no glidepath code) at the
// cruise below; the measured value sits beside each threshold.
#include "fsw/types.hpp"
#include "sim/plant.hpp"

#include "tests/support.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <cmath>
#include <filesystem>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace glidepath::sim {

namespace {

// Level cruise at 4000 ft and 100 kt calibrated, heading east.
constexpr InitialCondition kCruise{
    .position = {.latitude_rad = 37.4 * test::kDegree,
                 .longitude_rad = -122.0 * test::kDegree},
    .altitude_m = 4000.0 * test::kFoot,
    .calibrated_airspeed_m_s = 100.0 * test::kKnot,
    .heading_rad = 90.0 * test::kDegree};

// Holds the same commands for the given time and returns the final state.
fsw::VehicleState Fly(Plant& plant, const fsw::ActuatorCommands& commands,
                      double seconds) {
  const long steps = std::lround(seconds * kRateHz);
  for (long i = 0; i < steps; ++i) plant.step(commands);
  return plant.truth();
}

bool AllFinite(const fsw::VehicleState& s) {
  for (const double v :
       {s.time_s, s.latitude_rad, s.longitude_rad, s.altitude_m, s.roll_rad,
        s.pitch_rad, s.heading_rad, s.roll_rate_rad_s, s.pitch_rate_rad_s,
        s.yaw_rate_rad_s, s.calibrated_airspeed_m_s, s.climb_rate_m_s}) {
    if (!std::isfinite(v)) return false;
  }
  return true;
}

// State after flying from trim with one command offset from its trim value.
fsw::VehicleState Offset(double fsw::ActuatorCommands::* field, double delta,
                         double seconds) {
  Plant plant(test::kJsbsimRoot, kCruise);
  fsw::ActuatorCommands commands = plant.trim_commands();
  commands.*field += delta;
  return Fly(plant, commands, seconds);
}

}  // namespace

TEST_CASE("the trimmed state starts at the initial condition at time zero") {
  const Plant plant(test::kJsbsimRoot, kCruise);
  const fsw::VehicleState s = plant.truth();
  CHECK(s.time_s == 0.0);
  CHECK(std::abs(s.latitude_rad - kCruise.position.latitude_rad) < 1e-9);
  CHECK(std::abs(s.longitude_rad - kCruise.position.longitude_rad) < 1e-9);
  CHECK(std::abs(s.altitude_m - kCruise.altitude_m) < 1e-6);
  CHECK(std::abs(s.heading_rad - kCruise.heading_rad) < 1e-6);
}

TEST_CASE("trim commands hold level cruise for 60 s") {
  Plant plant(test::kJsbsimRoot, kCruise);
  const fsw::ActuatorCommands trim = plant.trim_commands();
  for (int i = 0; i < 60 * 120; ++i) {
    plant.step(trim);
    REQUIRE(AllFinite(plant.truth()));
  }
  const fsw::VehicleState s = plant.truth();
  CHECK(std::abs(s.time_s - 60.0) < 1e-9);
  CHECK(std::abs(s.altitude_m - kCruise.altitude_m) < 0.6);  // measured 0.095
  CHECK(std::abs(s.calibrated_airspeed_m_s - kCruise.calibrated_airspeed_m_s) <
        0.25);  // measured 0.004
  CHECK(std::abs(s.heading_rad - kCruise.heading_rad) < 0.01);  // 4e-5
  CHECK(std::abs(s.roll_rad) < 0.01);                           // 2e-5
  CHECK(std::abs(s.climb_rate_m_s) < 0.1);
}

TEST_CASE("identical runs give identical states") {
  Plant a(test::kJsbsimRoot, kCruise);
  Plant b(test::kJsbsimRoot, kCruise);
  fsw::ActuatorCommands commands = a.trim_commands();
  commands.elevator -= 0.1;
  CHECK(Fly(a, commands, 10.0) == Fly(b, commands, 10.0));
}

TEST_CASE("each command moves the aircraft in the JSBSim sign convention") {
  const double level_pitch =
      Offset(&fsw::ActuatorCommands::elevator, 0.0, 2.0).pitch_rad;
  // Negative elevator pulls the nose up: measured +23.6 deg in 2 s.
  CHECK(Offset(&fsw::ActuatorCommands::elevator, -0.3, 2.0).pitch_rad >
        level_pitch + 10.0 * test::kDegree);
  // Positive elevator pushes the nose down: measured -22.4 deg.
  CHECK(Offset(&fsw::ActuatorCommands::elevator, 0.3, 2.0).pitch_rad <
        level_pitch - 10.0 * test::kDegree);
  // Positive aileron rolls right: measured +27.9 deg.
  CHECK(Offset(&fsw::ActuatorCommands::aileron, 0.3, 2.0).roll_rad >
        15.0 * test::kDegree);
  // Positive rudder yaws the nose left: measured -5.8 deg of heading.
  CHECK(Offset(&fsw::ActuatorCommands::rudder, 0.3, 2.0).heading_rad <
        kCruise.heading_rad - 2.0 * test::kDegree);
  // Closing the throttle loses height: measured -119 m in 20 s.
  CHECK(Offset(&fsw::ActuatorCommands::throttle, -1.0, 20.0).altitude_m <
        kCruise.altitude_m - 60.0);
}

TEST_CASE("commands outside their range are clamped") {
  // JSBSim itself does not clamp: elevator -5 and -1 give different pitch
  // there. Each pair below lands beyond the same limit, so it must match.
  CHECK(Offset(&fsw::ActuatorCommands::elevator, -5.0, 2.0) ==
        Offset(&fsw::ActuatorCommands::elevator, -1.0, 2.0));
  CHECK(Offset(&fsw::ActuatorCommands::aileron, 5.0, 2.0) ==
        Offset(&fsw::ActuatorCommands::aileron, 1.0, 2.0));
  // fsw::Trim throttle is 0.72, so both offsets fall below the 0 limit.
  CHECK(Offset(&fsw::ActuatorCommands::throttle, -5.0, 2.0) ==
        Offset(&fsw::ActuatorCommands::throttle, -1.0, 2.0));
}

TEST_CASE("a non-finite command is rejected") {
  Plant plant(test::kJsbsimRoot, kCruise);
  fsw::ActuatorCommands commands = plant.trim_commands();
  commands.aileron = std::numeric_limits<double>::quiet_NaN();
  CHECK_THROWS_AS(plant.step(commands), std::invalid_argument);
}

TEST_CASE("a missing JSBSim root names the path") {
  CHECK_THROWS_WITH(Plant("/nonexistent/jsbsim", kCruise),
                    Catch::Matchers::ContainsSubstring("/nonexistent/jsbsim"));
}

TEST_CASE("an untrimmable airspeed reports a trim failure") {
  // Measured: JSBSim's full trim throws at 10 kt and at 30 kt.
  InitialCondition slow = kCruise;
  slow.calibrated_airspeed_m_s = 10.0 * test::kKnot;
  CHECK_THROWS_WITH(Plant(test::kJsbsimRoot, slow),
                    Catch::Matchers::ContainsSubstring("trim"));
}
}  // namespace glidepath::sim