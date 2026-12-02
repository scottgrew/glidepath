// Closed-loop guardrail for flight-plan following: the "approach" scenario
// flies from cruise onto the extended centerline of KPAO runway 31 and makes
// a low pass at 1000 ft. The centerline comes from the FAA's surveyed runway
// ends, not from the plan, so a misplaced fix shows up here. The director's
// reference (raw JSBSim, L1 guidance) stayed within 3.2 m of the centerline
// from 4 nm out and crossed the threshold 0.2 m off it at 997 ft.
#include "app/flight.hpp"
#include "tests/support.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <vector>

namespace glidepath::app {

TEST_CASE("the approach scenario flies the KPAO runway 31 centerline") {
  const Scenario* approach = FindScenario("approach");
  REQUIRE(approach != nullptr);
  std::vector<CycleRecord> records;
  Fly(*approach, test::kJsbsimRoot,
      [&](const CycleRecord& record) { records.push_back(record); });
  REQUIRE(!records.empty());

  double max_off_centerline_on_final = 0.0;
  double max_bank = 0.0;
  double min_airspeed = 1e9;
  bool crossed_threshold = false;
  double threshold_offset = 0.0;
  double threshold_altitude = 0.0;
  double previous_along = -1e9;
  for (const CycleRecord& r : records) {
    REQUIRE(std::isfinite(r.truth.latitude_rad));
    const auto p =
        test::RunwayFrame(r.truth.latitude_rad, r.truth.longitude_rad);
    max_bank = std::max(max_bank, std::abs(r.truth.roll_rad));
    min_airspeed = std::min(min_airspeed, r.truth.calibrated_airspeed_m_s);
    const bool on_final = p.along > -4.0 * test::kNauticalMile &&
                          p.along < 0.0 && std::abs(p.across) < 2000.0;
    if (on_final) {
      max_off_centerline_on_final =
          std::max(max_off_centerline_on_final, std::abs(p.across));
    }
    if (!crossed_threshold && previous_along < 0.0 && p.along >= 0.0 &&
        std::abs(p.across) < 2000.0) {
      crossed_threshold = true;
      threshold_offset = std::abs(p.across);
      threshold_altitude = r.truth.altitude_m;
    }
    previous_along = p.along;
  }
  REQUIRE(crossed_threshold);
  CHECK(threshold_offset < 15.0);             // measured 0.2 m
  CHECK(max_off_centerline_on_final < 25.0);  // measured 3.2 m
  CHECK(std::abs(threshold_altitude - 1000.0 * test::kFoot) <
        50.0 * test::kFoot);                 // measured 997 ft
  CHECK(max_bank < 30.0 * test::kDegree);    // measured 26.5 deg
  CHECK(min_airspeed > 65.0 * test::kKnot);  // measured 74.1 kt
}

}  // namespace glidepath::app
