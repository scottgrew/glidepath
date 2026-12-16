#include "app/telemetry.hpp"

#include "app/flight.hpp"
#include "fsw/autopilot.hpp"
#include "fsw/types.hpp"
#include "fsw/units.hpp"

#include <foxglove/channel.hpp>
#include <foxglove/error.hpp>
#include <foxglove/mcap.hpp>
#include <foxglove/messages.hpp>
#include <foxglove/schema.hpp>
#include <foxglove/websocket.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <format>
#include <iterator>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace glidepath::app {
namespace {

using fsw::kDegree;
using fsw::kFoot;
using fsw::kKnot;
using fsw::Targets;
using fsw::VehicleState;

// Values in pilot units for the plots; everything else in the log is SI.
// Those with a target are logged beside it.
struct DisplayField {
  std::string_view name;
  double unit;
  double VehicleState::* state;
  double Targets::* target = nullptr;
};
constexpr auto kDisplayFields = std::to_array<DisplayField>({
    {.name = "altitude_ft",
     .unit = kFoot,
     .state = &VehicleState::altitude_m,
     .target = &Targets::altitude_m},
    {.name = "airspeed_kt",
     .unit = kKnot,
     .state = &VehicleState::calibrated_airspeed_m_s,
     .target = &Targets::calibrated_airspeed_m_s},
    {.name = "heading_deg",
     .unit = kDegree,
     .state = &VehicleState::heading_rad,
     .target = &Targets::heading_rad},
    {.name = "bank_deg", .unit = kDegree, .state = &VehicleState::roll_rad},
    {.name = "pitch_deg", .unit = kDegree, .state = &VehicleState::pitch_rad},
    {.name = "climb_rate_fpm",
     .unit = kFoot / 60.0,
     .state = &VehicleState::climb_rate_m_s},
});

double Display(const DisplayField& field, double value) {
  const double shown = value / field.unit;
  // Headings read 0 to 360, like a compass card.
  return field.state == &VehicleState::heading_rad
             ? shown - 360.0 * std::floor(shown / 360.0)
             : shown;
}

// The JSON schema of /flight, and its messages: the same walk over the
// record, so the two cannot disagree.
enum class Form : std::uint8_t { kSchema, kMessage };

void AppendJson(std::string& out, Form form, const CycleRecord& record) {
  const bool schema = form == Form::kSchema;
  const std::string_view open =
      schema ? R"({"type":"object","properties":{)" : "{";
  const std::string_view close = schema ? "}}" : "}";
  const auto key = [&](std::string_view prefix, std::string_view name) {
    std::format_to(std::back_inserter(out), R"({}"{}{}":)",
                   out.back() == '{' ? "" : ",", prefix, name);
  };
  const auto number = [&](std::string_view prefix, std::string_view name,
                          double value) {
    key(prefix, name);
    if (schema) {
      out += R"({"type":"number"})";
    } else {
      std::format_to(std::back_inserter(out), "{}", value);
    }
  };

  out += open;
  number("", "time_s", record.truth.time_s);
  VisitRecord(record, [&](std::string_view group, std::string_view /*prefix*/,
                          const auto& fields, const auto& values) {
    key("", group);
    out += open;
    for (const auto& [name, member] : fields) {
      number("", name, values.*member);
    }
    out += close;
  });
  key("", "display");
  out += open;
  for (const DisplayField& field : kDisplayFields) {
    number("", field.name, Display(field, record.truth.*field.state));
    if (field.target != nullptr) {
      number("target_", field.name,
             Display(field, record.targets.*field.target));
    }
  }
  out += close;
  out += close;
}

void Check(foxglove::FoxgloveError error, std::string_view action) {
  if (error != foxglove::FoxgloveError::Ok) {
    throw std::runtime_error(
        std::format("{}: {}", action, foxglove::strerror(error)));
  }
}

template <typename Value>
Value Unwrap(foxglove::FoxgloveResult<Value> result, std::string_view action) {
  if (!result.has_value()) {
    Check(result.error(), action);
  }
  return std::move(result.value());
}

foxglove::RawChannel OpenFlightChannel() {
  std::string text;
  AppendJson(text, Form::kSchema, {});
  const auto bytes = std::as_bytes(std::span(text));
  return Unwrap(
      foxglove::RawChannel::create("/flight", "json",
                                   foxglove::Schema{.name = "glidepath.Flight",
                                                    .encoding = "jsonschema",
                                                    .data = bytes.data(),
                                                    .data_len = bytes.size()}),
      "cannot create /flight");
}

}  // namespace

Telemetry::Telemetry(const TelemetryOptions& options)
    : flight_(OpenFlightChannel()),
      position_(
          Unwrap(foxglove::messages::LocationFixChannel::create("/position"),
                 "cannot create /position")),
      start_ns_(static_cast<std::uint64_t>(
          std::chrono::nanoseconds(
              std::chrono::system_clock::now().time_since_epoch())
              .count())) {
  if (options.live_port != 0) {
    foxglove::WebSocketServerOptions server;
    server.name = "glidepath";
    server.port = options.live_port;
    server_ = Unwrap(foxglove::WebSocketServer::create(std::move(server)),
                     std::format("cannot start port {}", options.live_port));
  }
  if (!options.recording.empty()) {
    const std::string path = options.recording.string();
    foxglove::McapWriterOptions writer;
    writer.path = path;
    writer.truncate = true;
    writer_ = Unwrap(foxglove::McapWriter::create(writer),
                     std::format("cannot create {}", path));
  }
}

void Telemetry::publish(const CycleRecord& record) {
  json_.clear();
  AppendJson(json_, Form::kMessage, record);
  const auto stamp =
      start_ns_ + static_cast<std::uint64_t>(record.truth.time_s * 1e9);
  const auto bytes = std::as_bytes(std::span(json_));
  Check(flight_.log(bytes.data(), bytes.size(), stamp), "cannot log /flight");

  foxglove::messages::LocationFix fix;
  fix.frame_id = "aircraft";
  fix.latitude = record.truth.latitude_rad / kDegree;
  fix.longitude = record.truth.longitude_rad / kDegree;
  fix.altitude = record.truth.altitude_m;
  Check(position_.log(fix, stamp), "cannot log /position");
}

void Telemetry::close() {
  if (writer_) Check(writer_->close(), "cannot close recording");
  if (server_) Check(server_->stop(), "cannot stop live server");
  writer_.reset();
  server_.reset();
}

}  // namespace glidepath::app
