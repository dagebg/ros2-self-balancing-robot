#pragma once

/// @file
/// Template for local credentials. Copy to `secrets.hpp` (git-ignored) and edit.
/// Without `secrets.hpp` the build falls back to these placeholder values.

/// Credentials that must not be committed.
namespace robot::secrets {

/// Name of the WiFi network the ESP32 joins (2.4 GHz).
inline constexpr const char* kWifiSsid = "my-wifi";
/// Password of that network.
inline constexpr const char* kWifiPassword = "change-me-please";
/// Password for firmware updates over WiFi. Choose a new one, not the WiFi password.
inline constexpr const char* kOtaPassword = "change-me-too";

}  // namespace robot::secrets
