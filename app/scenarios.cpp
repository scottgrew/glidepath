#include "app/flight.hpp"
#include "fsw/geodesy.hpp"
#include "fsw/runway.hpp"
#include "fsw/units.hpp"
#include "sim/plant.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <format>
#include <string_view>
#include <vector>

namespace glidepath::app {
namespace {

using fsw::kDegree;
using fsw::kFoot;
using fsw::kKnot;

std::vector<Scenario> MakeScenarios() {
  // Level cruise at 4000 ft and 100 kt heading east, over the San Francisco
  // peninsula (FlightGear's default scenery).
  const sim::InitialCondition cruise{
      .position = {.latitude_rad = 37.4 * kDegree,
                   .longitude_rad = -122.0 * kDegree},
      .altitude_m = 4000.0 * kFoot,
      .calibrated_airspeed_m_s = 100.0 * kKnot,
      .heading_rad = 90.0 * kDegree};
  const fsw::RunwayAxis runway(fsw::kPaloAlto31);

  std::vector<Scenario> scenarios{
      {.name = "hold",
       .description = "Holds level cruise at 4000 ft and 100 kt, heading east",
       .start = cruise,
       .duration_s = 60.0},
      {.name = "climb",
       .description = "Climbs 500 ft",
       .start = cruise,
       .duration_s = 90.0,
       .changes = {{.at_s = 5.0, .altitude_m = 4500.0 * kFoot}}},
      {.name = "turn",
       .description = "Turns right from heading 090 to 180",
       .start = cruise,
       .duration_s = 60.0,
       .changes = {{.at_s = 5.0, .heading_rad = 180.0 * kDegree}}},
      {.name = "slow",
       .description = "Slows from 100 to 90 kt",
       .start = cruise,
       .duration_s = 60.0,
       .changes = {{.at_s = 5.0, .calibrated_airspeed_m_s = 90.0 * kKnot}}},
      {.name = "tour",
       .description = "Climbs, turns, slows, then descends and turns back up "
                      "to speed over five minutes",
       .start = cruise,
       .duration_s = 300.0,
       .changes = {{.at_s = 10.0, .altitude_m = 4500.0 * kFoot},
                   {.at_s = 70.0, .heading_rad = 180.0 * kDegree},
                   {.at_s = 110.0, .calibrated_airspeed_m_s = 85.0 * kKnot},
                   {.at_s = 150.0,
                    .altitude_m = 4000.0 * kFoot,
                    .heading_rad = 300.0 * kDegree},
                   {.at_s = 230.0, .calibrated_airspeed_m_s = 100.0 * kKnot}}},
      {.name = "approach",
       .description = "Flies a flight plan onto final for Palo Alto runway 31 "
                      "and makes a low pass",
       .start = cruise,
       .duration_s = 700.0,
       .mission = Mission::kApproach}};

  // Starts at the final approach fix.
  Scenario autoland{
      .name = "autoland",
      .description = "Lands on Palo Alto runway 31 from the final approach fix",
      .start = {.position = runway.frame.ToGeo(-4.0 * fsw::kNauticalMile *
                                               runway.direction),
                .altitude_m = 1300.0 * kFoot,
                .calibrated_airspeed_m_s = 80.0 * kKnot,
                .heading_rad = runway.heading_rad,
                .terrain_elevation_m = runway.elevation_m},
      .duration_s = 400.0,
      .mission = Mission::kLand,
      .state_source = StateSource::kEstimate};
  scenarios.push_back(autoland);
  for (const int knots : {10, 5}) {
    for (const std::string_view side : {"left", "right"}) {
      autoland.name = std::format("autoland_xwind_{}_{}", side, knots);
      autoland.description = std::format(
          "Autoland with {} kt crosswind from the {} of the landing direction",
          knots, side);
      const double from = side == "left" ? -90.0 * kDegree : 90.0 * kDegree;
      autoland.start.wind = {.speed_m_s = knots * kKnot,
                             .from_rad = runway.heading_rad + from};
      scenarios.push_back(autoland);
    }
  }

  scenarios.push_back(
      {.name = "takeoff",
       .description =
           "Takes off from Palo Alto runway 31 and climbs to 1000 ft",
       .start = {.position = fsw::kPaloAlto31.threshold,
                 .altitude_m = runway.elevation_m,
                 .heading_rad = runway.heading_rad,
                 .terrain_elevation_m = runway.elevation_m,
                 .on_ground = true},
       .duration_s = 120.0,
       .mission = Mission::kTakeOff});
  return scenarios;
}

}  // namespace

const std::vector<Scenario>& Scenarios() {
  static const std::vector<Scenario> kScenarios = MakeScenarios();
  return kScenarios;
}

const Scenario* FindScenario(std::string_view name) {
  const auto it = std::ranges::find(Scenarios(), name, &Scenario::name);
  return it == Scenarios().end() ? nullptr : &*it;
}

}  // namespace glidepath::app
