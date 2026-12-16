// Publishes every flight cycle to Foxglove/Lichtblick: live over WebSocket,
// recorded to MCAP, or both. Channels: /flight (JSON: state, targets,
// commands, and a display block in feet, knots and degrees) and /position
// (foxglove.LocationFix, for the map panel).
#pragma once
#include "app/flight.hpp"

#include <foxglove/channel.hpp>
#include <foxglove/mcap.hpp>
#include <foxglove/messages.hpp>
#include <foxglove/websocket.hpp>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

namespace glidepath::app {

struct TelemetryOptions {
  std::uint16_t live_port = 0;      // 0: no live server.
  std::filesystem::path recording;  // Empty: no MCAP file.
};

class Telemetry {
 public:
  // Throws std::runtime_error naming the port or path that failed.
  explicit Telemetry(const TelemetryOptions& options);

  // Logs one record on both channels, stamped at the recording's start time
  // plus the record's simulation time. Throws on a failed log.
  void publish(const CycleRecord& record);
  // Finishes the recording and stops the server. Throws on failure; the
  // destructor does the same without reporting it.
  void close();

 private:
  foxglove::RawChannel flight_;
  foxglove::messages::LocationFixChannel position_;
  std::optional<foxglove::WebSocketServer> server_;
  std::optional<foxglove::McapWriter> writer_;
  std::string json_;        // Reused by every message.
  std::uint64_t start_ns_;  // Wall clock at construction, ns since epoch.
};

}  // namespace glidepath::app
