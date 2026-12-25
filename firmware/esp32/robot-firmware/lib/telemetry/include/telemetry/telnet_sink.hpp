#pragma once

/// @file
/// Debug access over WiFi: a telnet log sink and firmware updates (OTA).
///
/// UART0 is reserved for the Raspberry Pi link, so this is the firmware's human-readable
/// log channel. From the same network: `nc -4 robot.local 23`.

#include <WiFi.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>

#include "logging/logger.hpp"

namespace robot::telemetry {

/// Joins the WiFi network as `robot.local` and prepares updates over WiFi.
/// Returns at once: the connection is made, and restored if lost, in the background.
/// Updates are only accepted while `ArduinoOTA.handle()` is being called.
void startWifi(const char* ssid, const char* password, const char* ota_password);

/// Log sink that streams messages to a single telnet client.
///
/// A new connection replaces a client that has gone away; while a client is connected,
/// further connection attempts are rejected. Thread-safe.
class TelnetSink final : public logging::Sink {
 public:
  explicit TelnetSink(std::uint16_t port) : server_(port) {}

  /// Starts listening. Call after startWifi().
  void begin();

  /// Accepts pending connections and keeps the WiFi connected. Call periodically from one task.
  void poll();

  /// Never blocks: lines are dropped while the connection is stalled.
  void write(logging::Level level, std::string_view message) override { send(level, message); }

  /// Like write(), but tells whether the line was accepted, so that it can be sent again.
  bool send(logging::Level level, std::string_view message);

  /// True while a telnet client is connected.
  [[nodiscard]] bool connected();

  /// Next byte typed by the telnet client, or -1 if none is pending.
  [[nodiscard]] int read();

 private:
  [[nodiscard]] bool clientConnected();  // requires mutex_ held

  WiFiServer server_;
  WiFiClient client_;
  std::uint32_t last_sent_ms_ = 0;
  std::array<char, 256> pending_{};  ///< rest of a line that was only sent in part
  std::size_t pending_size_ = 0;
  std::mutex mutex_;
};

}  // namespace robot::telemetry
