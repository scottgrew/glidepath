// Flight-plan following: steers along each leg with L1 guidance (Park, Deyst
// and How, 2004), the lateral law ArduPlane flies.
#pragma once
#include "fsw/autopilot.hpp"
#include "fsw/geodesy.hpp"
#include "fsw/runway.hpp"
#include "fsw/types.hpp"

#include <Eigen/Core>
#include <cstddef>
#include <vector>

namespace glidepath::fsw {

struct Waypoint {
  Eigen::Vector2d position;  // In the plan's frame.
  double altitude_m;
  double calibrated_airspeed_m_s;
};

struct FlightPlan {
  LocalFrame frame;
  std::vector<Waypoint> waypoints;  // Never empty.
};

// A straight-in approach at 80 kt: the final approach fix 4 nm before the
// threshold at 1300 ft, then a pass over the threshold and the far end at
// 1000 ft.
FlightPlan StraightIn(const RunwayAxis& runway);

struct Guidance {
  // One cycle: the targets for the autopilot (bank command, plus the active
  // waypoint's altitude and airspeed). Advances past a waypoint once the
  // aircraft crosses the line through it square to the leg. No heap.
  Targets Update(const VehicleState& state) noexcept;

  FlightPlan plan;
  Eigen::Vector2d leg_start;  // Where the plan was started, then waypoints.
  std::size_t active = 0;     // Index of the waypoint being flown to.
  bool complete = false;      // Every waypoint passed; the last leg continues.
};

// Starts the plan from the aircraft's position.
Guidance StartPlan(FlightPlan plan, const VehicleState& state);

}  // namespace glidepath::fsw
