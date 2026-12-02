// Closed-loop guardrail for takeoff from KPAO runway 31.
#include "app/flight.hpp"
#include "tests/support.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <filesystem>
#include <optional>
#include <vector>

namespace glidepath::app {

TEST_CASE("takeoff from KPAO runway 31 reaches 1000 ft") {
  const Scenario* takeoff = FindScenario("takeoff");
  REQUIRE(takeoff != nullptr);
  std::vector<CycleRecord> records;
  Fly(*takeoff, test::kJsbsimRoot,
      [&](const CycleRecord& record) { records.push_back(record); });
  REQUIRE(!records.empty());

  std::optional<std::size_t> liftoff;
  double max_rollout_across = 0.0;
  double max_ground_pitch = 0.0;
  double min_airspeed_after_liftoff = 1e9;
  std::optional<double> time_to_1000ft;

  for (std::size_t i = 0; i < records.size(); ++i) {
    const CycleRecord& r = records[i];
    const auto p =
        test::RunwayFrame(r.truth.latitude_rad, r.truth.longitude_rad);

    if (!liftoff.has_value() && !r.truth.main_gear_on_ground) {
      liftoff = i;
    }

    if (!liftoff.has_value()) {
      max_rollout_across = std::max(max_rollout_across, std::abs(p.across));
      if (r.truth.main_gear_on_ground) {
        max_ground_pitch = std::max(max_ground_pitch, r.truth.pitch_rad);
      }
    }

    if (liftoff.has_value() && i >= *liftoff) {
      min_airspeed_after_liftoff =
          std::min(min_airspeed_after_liftoff, r.truth.calibrated_airspeed_m_s);
    }

    if (!time_to_1000ft.has_value() &&
        r.truth.height_above_ground_m >= 1000.0 * test::kFoot) {
      time_to_1000ft = r.truth.time_s;
    }
  }

  REQUIRE(liftoff.has_value());
  const auto at_liftoff =
      test::RunwayFrame(records[*liftoff].truth.latitude_rad,
                        records[*liftoff].truth.longitude_rad);
  CHECK(at_liftoff.along < 450.0);  // reference liftoff 263 m
  CHECK(max_rollout_across < 2.0);
  CHECK(max_ground_pitch < 12.0 * test::kDegree);
  CHECK(std::abs(at_liftoff.across) < 20.0);
  CHECK(min_airspeed_after_liftoff > 55.0 * test::kKnot);
  REQUIRE(time_to_1000ft.has_value());
  CHECK(*time_to_1000ft < 100.0);  // reference 68.4 s
}

}  // namespace glidepath::app
