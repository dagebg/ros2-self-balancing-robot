#include "telemetry/telnet_sink.hpp"

#include <ArduinoOTA.h>

#include <string_view>

namespace robot::telemetry {

namespace {
constexpr const char* kHostname = "robot";
constexpr std::string_view kGreeting = "robot firmware log stream\r\n";
constexpr std::string_view kLineEnd = "\r\n";
}  // namespace

void startWifi(const char* ssid, const char* password, const char* ota_password) {
  WiFi.setHostname(kHostname);
  // WiFi sleep makes the connection slow and causes false pulses on GPIO 36 (encoder J6).
  WiFi.setSleep(false);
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
}

void TelnetSink::write(logging::Level level, std::string_view message) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!clientConnected()) {
    return;
  }
  client_.write(logging::toString(level).data(), logging::toString(level).size());
  client_.write(' ');
  client_.write(message.data(), message.size());
  client_.write(kLineEnd.data(), kLineEnd.size());
}

int TelnetSink::read() {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!clientConnected() || client_.available() <= 0) {
    return -1;
  }
  return client_.read();
}

}  // namespace robot::telemetry
