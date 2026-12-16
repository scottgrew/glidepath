// Named flight scenarios and the loop that flies them: the JSBSim plant at
// sim::kRateHz and the flight software at fsw::kControlRateHz.
#pragma once
#include "fsw/autopilot.hpp"
#include "fsw/types.hpp"
#include "sim/plant.hpp"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace glidepath::app {

enum class StateSource : std::uint8_t { kTruth, kEstimate };

// What flies the aircraft: the scenario's own targets, the flight plan onto
// final for Palo Alto runway 31, or landing on or taking off from that runway.
enum class Mission : std::uint8_t { kTargets, kApproach, kLand, kTakeOff };

// A change of one or more autopilot targets at a scenario time.
struct TargetChange {
  double at_s{};
  std::optional<double> altitude_m;
  std::optional<double> heading_rad;
  std::optional<double> calibrated_airspeed_m_s;
};

struct Scenario {
  std::string name;
  std::string description;      // One line, shown by --help.
  sim::InitialCondition start;  // The first targets hold this state.
  double duration_s{};
  std::vector<TargetChange> changes;  // Sorted by at_s.
  Mission mission = Mission::kTargets;
  StateSource state_source = StateSource::kTruth;
};

// What one flight-software cycle saw and did.
struct CycleRecord {
  fsw::VehicleState truth{};
  std::optional<fsw::VehicleState> estimate;  // Empty until one is valid.
  fsw::Targets targets;
  fsw::ActuatorCommands commands{};
};

// Calls visit(group, column prefix, fields, values) for each part of a record:
// the one list behind the CSV columns and the telemetry messages.
template <typename Visit>
void VisitRecord(const CycleRecord& record, const Visit& visit) {
  visit("state", "", fsw::kStateFields, record.truth);
  visit("targets", "target_", fsw::kTargetFields, record.targets);
  visit("commands", "command_", fsw::kCommandFields, record.commands);
}

const std::vector<Scenario>& Scenarios();

// The scenario named `name`, or nullptr.
const Scenario* FindScenario(std::string_view name);

struct FlightOptions {
  bool stream_to_flightgear = false;
  std::uint64_t sensor_seed = 20261121;
  std::optional<StateSource> state_source;  // Replaces the scenario's.
};

// Trims at scenario.start, engages the autopilot and flies the scenario.
// Calls `record` once for the trimmed state (commands = trim) and once after
// every cycle, so a scenario gives duration_s * kControlRateHz + 1 records;
// a landing ends one cycle after the aircraft stops.
// Throws what sim::Plant throws.
void Fly(const Scenario& scenario, const std::filesystem::path& jsbsim_root,
         const std::function<void(const CycleRecord&)>& record,
         const FlightOptions& options = {});

}  // namespace glidepath::app
