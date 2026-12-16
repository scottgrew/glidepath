#include "app/flight.hpp"
#include "app/telemetry.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <optional>
#include <ostream>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

namespace {

using glidepath::app::CycleRecord;

constexpr std::string_view kUsagePrefix =
    R"(usage: glidepath [--scenario NAME] [--out PATH] [--jsbsim-root PATH]
       [--live] [--record PATH] [--flightgear]
Flies a Cessna 172P in JSBSim under the glidepath autopilot and writes every
autopilot cycle (40 Hz) to CSV: true state, targets and commands.
  --scenario NAME      one of the scenarios below, default tour
  --out PATH           CSV output, default flight.csv
  --jsbsim-root PATH   JSBSim checkout with aircraft/, engine/, systems/
  --live               serve live telemetry to Lichtblick on ws://localhost:8765
  --record PATH        also write the telemetry to an MCAP file
  --flightgear         stream to FlightGear on UDP 5550 (start FlightGear first)
scenarios:
)";

// Lichtblick and Foxglove connect to this port by default.
constexpr std::uint16_t kLivePort = 8765;

struct Options {
  std::string_view scenario = "tour";
  std::string_view out = "flight.csv";
  std::string_view jsbsim_root = GLIDEPATH_JSBSIM_ROOT;
  std::string_view record;
  bool live = false;
  bool flightgear = false;
};

constexpr auto kValueFlags =
    std::to_array<std::pair<std::string_view, std::string_view Options::*>>(
        {{"--scenario", &Options::scenario},
         {"--out", &Options::out},
         {"--jsbsim-root", &Options::jsbsim_root},
         {"--record", &Options::record}});
constexpr auto kSwitches =
    std::to_array<std::pair<std::string_view, bool Options::*>>(
        {{"--live", &Options::live}, {"--flightgear", &Options::flightgear}});

// A wrong command line: reported with the usage text, exit code 2.
struct UsageError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

Options Parse(std::span<char* const> args) {
  Options options;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view flag = args[i];
    const auto named = [&](const auto& entry) { return entry.first == flag; };
    if (const auto* const found = std::ranges::find_if(kSwitches, named);
        found != kSwitches.end()) {
      options.*found->second = true;
      continue;
    }
    const auto* const found = std::ranges::find_if(kValueFlags, named);
    if (found == kValueFlags.end()) {
      throw UsageError(std::format("unknown option '{}'", flag));
    }
    if (++i == args.size()) {
      throw UsageError(std::format("{} requires a value", flag));
    }
    options.*found->second = args[i];
  }
  return options;
}

void WriteUsage(std::ostream& out) {
  out << kUsagePrefix;
  for (const glidepath::app::Scenario& scenario : glidepath::app::Scenarios()) {
    out << std::format("  {:<7} {}\n", scenario.name, scenario.description);
  }
}

// Writes each record as it is flown, so memory does not grow with the flight.
// The file is created at the first record: a flight that cannot start leaves
// an old one alone.
class CsvLog {
 public:
  explicit CsvLog(std::string_view path) : path_(path) {}

  void Write(const CycleRecord& record) {
    if (!out_.is_open()) {
      out_.open(path_);
      WriteLine(record, true);
    }
    WriteLine(record, false);
  }

  void Close() {
    out_.close();
    CheckWritten();
  }

 private:
  void WriteLine(const CycleRecord& record, bool header) {
    line_.clear();
    VisitRecord(record, [&](std::string_view /*group*/, std::string_view prefix,
                            const auto& fields, const auto& values) {
      for (const auto& [name, member] : fields) {
        if (header) {
          line_.append(prefix).append(name);
        } else {
          std::array<char, 32> digits{};
          const auto end =
              std::to_chars(digits.begin(), digits.end(), values.*member);
          line_.append(digits.begin(), end.ptr);
        }
        line_ += ',';
      }
    });
    line_.back() = '\n';
    out_ << line_;
    CheckWritten();
  }

  void CheckWritten() const {
    if (!out_) {
      throw std::runtime_error(std::format("cannot write {}", path_.string()));
    }
  }

  std::filesystem::path path_;
  std::ofstream out_;
  std::string line_;  // Reused by every row.
};

void Run(const Options& options) {
  const glidepath::app::Scenario* const scenario =
      glidepath::app::FindScenario(options.scenario);
  if (scenario == nullptr) {
    throw UsageError(std::format("unknown scenario '{}'", options.scenario));
  }
  std::optional<glidepath::app::Telemetry> telemetry;
  if (options.live || !options.record.empty()) {
    telemetry.emplace(glidepath::app::TelemetryOptions{
        .live_port = options.live ? kLivePort : std::uint16_t{0},
        .recording = options.record});
  }

  CsvLog log(options.out);
  const bool pace = options.live || options.flightgear;
  const auto wall_start = std::chrono::steady_clock::now();
  glidepath::app::Fly(
      *scenario, options.jsbsim_root,
      [&](const CycleRecord& record) {
        if (telemetry) telemetry->publish(record);
        if (pace) {
          std::this_thread::sleep_until(
              wall_start + std::chrono::duration<double>(record.truth.time_s));
        }
        log.Write(record);
      },
      {.stream_to_flightgear = options.flightgear});
  if (telemetry) telemetry->close();
  log.Close();
}

}  // namespace

int main(int argc, char* argv[]) {
  try {
    const auto args =
        std::span(argv, static_cast<std::size_t>(argc)).subspan(1);
    if (args.size() == 1 && args[0] == std::string_view("--help")) {
      WriteUsage(std::cout);
      return 0;
    }
    Run(Parse(args));
    return 0;
  } catch (const UsageError& e) {
    std::cerr << "glidepath: " << e.what() << '\n';
    WriteUsage(std::cerr);
    return 2;
  } catch (const std::exception& e) {
    std::cerr << "glidepath: " << e.what() << '\n';
    return 1;
  }
}
