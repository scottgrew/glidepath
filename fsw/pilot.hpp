// The flight software's top level: the active mode sets the targets and the
// autopilot flies them.
#pragma once
#include "fsw/autopilot.hpp"
#include "fsw/guidance.hpp"
#include "fsw/landing.hpp"
#include "fsw/takeoff.hpp"
#include "fsw/types.hpp"

#include <variant>

namespace glidepath::fsw {

// std::monostate holds the targets as they were last set.
using Mode = std::variant<std::monostate, Guidance, Landing, Takeoff>;

struct Pilot {
  // One cycle.
  ActuatorCommands Update(const VehicleState& state);

  Autopilot autopilot;
  Mode mode;
  Targets targets;
  bool done = false;  // Stopped on the runway.
};

}  // namespace glidepath::fsw
