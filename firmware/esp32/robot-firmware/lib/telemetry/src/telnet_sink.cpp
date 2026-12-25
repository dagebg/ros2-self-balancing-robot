#include "telemetry/telnet_sink.hpp"

#include <ArduinoOTA.h>
#include <lwip/sockets.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdio>
#include <string_view>

namespace robot::telemetry {

namespace {
constexpr const char* kHostname = "robot";
constexpr std::string_view kGreeting = "robot firmware log stream\r\n";
constexpr std::uint32_t kSendTimeoutMs = 2000;
constexpr std::uint32_t kReconnectMs = 10'000;

/// After a reset the ESP32 sometimes joins the network but never gets an IP address. The WiFi
/// library does not notice this, so join again after a while. Does not block.
void reconnectIfStuck() {
  static std::uint32_t last_ok_ms = 0;
  if (WiFi.status() == WL_CONNECTED) {
    last_ok_ms = millis();
  } else if (millis() - last_ok_ms >= kReconnectMs) {
    last_ok_ms = millis();
    WiFi.reconnect();
  }
}
}  // namespace

void startWifi(const char* ssid, const char* password, const char* ota_password) {
  WiFi.setHostname(kHostname);
  // WiFi sleep makes the connection slow and causes false pulses on GPIO 36 (encoder J6).
  WiFi.setSleep(false);
  // With several access points (mesh, repeater) take the strongest, not the first one found.
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.begin(ssid, password);
  ArduinoOTA.setHostname(kHostname);
  ArduinoOTA.setPassword(ota_password);
  ArduinoOTA.begin();
}

void TelnetSink::begin() {
  server_.begin();
  server_.setNoDelay(true);
}

bool TelnetSink::clientConnected() { return client_.connected() != 0; }

void TelnetSink::poll() {
  reconnectIfStuck();
  if (!server_.hasClient()) {
    return;
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  if (clientConnected()) {
    server_.available().stop();  // one client at a time
    return;
  }
  client_.stop();
  client_ = server_.available();
  client_.write(kGreeting.data(), kGreeting.size());
  last_sent_ms_ = millis();
  pending_size_ = 0;
}

bool TelnetSink::send(logging::Level level, std::string_view message) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!clientConnected()) {
    return false;
  }
  // WiFiClient::write() waits up to 10 s when the connection stalls, which stopped the whole
  // Arduino loop. Send without waiting and keep what did not fit.
  const auto flush = [this] {
    const ssize_t sent = ::send(client_.fd(), pending_.data(), pending_size_, MSG_DONTWAIT);
    if (sent > 0) {
      last_sent_ms_ = millis();
      pending_size_ -= static_cast<std::size_t>(sent);
      std::copy_n(pending_.begin() + sent, pending_size_, pending_.begin());
    } else if (errno != EAGAIN || millis() - last_sent_ms_ > kSendTimeoutMs) {
      client_.stop();
      pending_size_ = 0;
    }
  };
  if (pending_size_ > 0) {
    flush();
    if (pending_size_ > 0) {
      return false;
    }
  }
  const std::string_view tag = logging::toString(level);
  const int length =
      std::snprintf(pending_.data(), pending_.size(), "%.*s %.*s\r\n", static_cast<int>(tag.size()),
                    tag.data(), static_cast<int>(message.size()), message.data());
  pending_size_ = std::min(static_cast<std::size_t>(std::max(length, 0)), pending_.size() - 1);
  flush();
  return true;
}

bool TelnetSink::connected() {
  const std::lock_guard<std::mutex> lock(mutex_);
  return clientConnected();
}

int TelnetSink::read() {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!clientConnected() || client_.available() <= 0) {
    return -1;
  }
  return client_.read();
}

}  // namespace robot::telemetry
