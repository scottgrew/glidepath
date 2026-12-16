#include "fsw/pilot.hpp"

#include "fsw/autopilot.hpp"
#include "fsw/guidance.hpp"
#include "fsw/landing.hpp"
#include "fsw/takeoff.hpp"
#include "fsw/types.hpp"

#include <variant>

namespace glidepath::fsw {
namespace {

template <typename... Cases>
struct Match : Cases... {
  using Cases::operator()...;
};

}  // namespace

ActuatorCommands Pilot::Update(const VehicleState& state) {
  // One case per mode: a mode without one does not compile.
  const Step step = std::visit(
      Match{[&](std::monostate /*hold*/) { return Step{.targets = targets}; },
            [&](Guidance& guidance) {
              return Step{.targets = guidance.Update(state)};
            },
            [&](Landing& landing) {
              return landing.Update(state, autopilot.last_commands.throttle);
            },
            [&](Takeoff& takeoff) { return takeoff.Update(state); }},
      mode);
  done = step.done;
  if (step.ground) {
    return *step.ground;
  }
  targets = step.targets;
  ActuatorCommands commands = autopilot.Update(targets, state);
  commands.rudder = step.rudder.value_or(commands.rudder);
  return commands;
}

}  // namespace glidepath::fsw
