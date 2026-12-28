// Composition root of the robot firmware: creates the long-lived objects, wires them together and
// starts the tasks. All decisions live in the portable libraries; this file only connects them to
// the hardware and to FreeRTOS.
//
//   control task (core 1, high priority, 200 Hz): sensors -> ControlLoop -> motors
//   comms task   (core 0, medium priority)       : UART <-> protocol, telemetry, acks, logs
//   Arduino loop (core 1, lowest priority)       : telnet, OTA, state-change logging, statistics

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <WiFi.h>
#include <esp_task_wdt.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string_view>
#include <utility>

#include "app/control_loop.hpp"
#include "app/link.hpp"
#include "app/mailbox.hpp"
#include "board.hpp"
#include "credentials.hpp"
#include "diagnostics/i2c_scan.hpp"
#include "drivers/counter_extender.hpp"
#include "drivers/mpu6xxx.hpp"
#include "drivers/tb6612.hpp"
#include "hal_arduino/hal_arduino.hpp"
#include "logging/logger.hpp"
#include "pins.hpp"
#include "robot_config.hpp"
#include "robot_protocol/messages.hpp"
#include "telemetry/telnet_sink.hpp"

namespace {

namespace app = robot::app;
namespace board = robot::board;
namespace config = robot::config;
namespace drivers = robot::drivers;
namespace hal_arduino = robot::hal_arduino;
namespace pins = robot::pins;
namespace protocol = robot::protocol;

constexpr std::uint32_t kControlPeriodMs = 1000 / config::kLoopRate;
constexpr std::uint32_t kTelemetryPeriodUs = 1'000'000 / config::kTelemetryRate;
constexpr std::uint32_t kLinkTimeoutUs = 500'000;
constexpr std::uint32_t kCommsPeriodMs = 2;
constexpr std::uint32_t kWatchdogTimeoutS = 1;
constexpr std::uint32_t kMaxControlStallMs = 25;
constexpr std::uint32_t kImuRestartPeriodMs = 3000;
constexpr std::uint32_t kTelnetTimeoutMs = 1000;
constexpr std::uint32_t kStatsPeriodMs = 10'000;
constexpr std::uint32_t kStatusPeriodMs = 50;
constexpr std::uint32_t kControlStackBytes = 6144;
constexpr std::uint32_t kCommsStackBytes = 4096;
constexpr UBaseType_t kControlPriority = configMAX_PRIORITIES - 2;
constexpr UBaseType_t kCommsPriority = 5;
constexpr BaseType_t kControlCore = 1;
constexpr BaseType_t kCommsCore = 0;  // shares core 0 with WiFi; the control loop has core 1

// --- Hardware
// -------------------------------------------------------------------------------------

hal_arduino::ArduinoClock g_clock;
hal_arduino::SoftI2cBus g_i2c{pins::kI2cSda, pins::kI2cScl};
hal_arduino::SerialByteStream g_uart{Serial};

drivers::Mpu6xxx g_mpu9250{g_i2c, g_clock, pins::kMpu9250Address, drivers::MpuVariant::kMpu9250};
drivers::Mpu6xxx g_mpu6050{g_i2c, g_clock, pins::kMpu6050Address, drivers::MpuVariant::kMpu6050};
bool g_mpu9250_ok = false;
bool g_mpu6050_ok = false;

hal_arduino::GpioOutput g_standby{pins::kMotorStandby};
hal_arduino::LedcPwmOutput g_left_pwm{board::kLeftMotor.pwm, board::kLeftMotor.ledc_channel};
hal_arduino::GpioOutput g_left_in1{board::kLeftMotor.in1};
hal_arduino::GpioOutput g_left_in2{board::kLeftMotor.in2};
hal_arduino::LedcPwmOutput g_right_pwm{board::kRightMotor.pwm, board::kRightMotor.ledc_channel};
hal_arduino::GpioOutput g_right_in1{board::kRightMotor.in1};
hal_arduino::GpioOutput g_right_in2{board::kRightMotor.in2};
drivers::Tb6612 g_driver{g_standby};
drivers::HBridgeChannel g_left_motor{g_left_pwm, g_left_in1, g_left_in2, board::kLeftMotorInverted,
                                     board::kMaxMotorDuty};
drivers::HBridgeChannel g_right_motor{g_right_pwm, g_right_in1, g_right_in2,
                                      board::kRightMotorInverted, board::kMaxMotorDuty};

hal_arduino::PcntQuadratureCounter g_left_pcnt{PCNT_UNIT_0, board::kLeftEncoder.a,
                                               board::kLeftEncoder.b};
hal_arduino::PcntQuadratureCounter g_right_pcnt{PCNT_UNIT_1, board::kRightEncoder.a,
                                                board::kRightEncoder.b};
drivers::CounterExtender g_left_count{hal_arduino::PcntQuadratureCounter::kLimit};
drivers::CounterExtender g_right_count{hal_arduino::PcntQuadratureCounter::kLimit};

// --- Software
// -------------------------------------------------------------------------------------

app::ControlConfig makeControlConfig() {
  app::ControlConfig control;
  control.primary_mounting = board::kMpu9250Mounting;
  control.secondary_mounting = board::kMpu6050Mounting;
  control.geometry = {config::kWheelRadius, config::kTrackWidth};
  control.counts_per_wheel_rev = board::kCountsPerWheelRev;
  // The encoder direction is handled in ControlLoop so that raw counts stay visible in tests.
  control.left_encoder_inverted = board::kLeftEncoderInverted;
  control.right_encoder_inverted = board::kRightEncoderInverted;
  control.nominal_period = static_cast<float>(kControlPeriodMs) * 1e-3F;
  control.primary_balanced_pitch = robot::balance::degToRad(config::kMpu9250BalancedPitch);
  control.secondary_balanced_pitch = robot::balance::degToRad(config::kMpu6050BalancedPitch);
  return control;
}

robot::logging::Logger g_log;
robot::telemetry::TelnetSink g_telnet{pins::kTelnetPort};
app::LogQueue g_log_queue;
app::ProtocolLogSink g_protocol_log{g_log_queue};

app::ControlLoop g_control{makeControlConfig()};
app::Mailbox<app::MotionTarget> g_motion;
app::RequestQueue g_requests;
app::AckQueue g_acks;
app::RequestQueue g_telnet_requests;  // a queue has only one writer, so telnet needs its own
app::AckQueue g_telnet_acks;
app::Mailbox<app::TelemetrySnapshot> g_telemetry;
app::Link g_link{g_uart};
app::CommsService g_comms{
    g_link, {g_motion, g_requests, g_acks, g_telemetry, g_log_queue}, kTelemetryPeriodUs};
std::atomic<bool> g_ota_running{false};
std::atomic<int> g_imu_restarts{0};

/// Flight recorder: the last 12 s of balancing at the full control rate. `stream` sends it over
/// telnet and goes on live; ticks are numbered, so nothing is lost when the connection stalls.
struct RecordedTick {
  std::int16_t pitch;                    ///< [0.01 deg]
  std::int16_t pitch_rate;               ///< [0.1 deg/s]
  std::int16_t yaw_rate;                 ///< [0.1 deg/s]
  std::int16_t left, right;              ///< motor commands [0.001]
  std::int16_t left_ticks, right_ticks;  ///< encoder counts, low 16 bits
  std::int16_t target_velocity;          ///< [mm/s]
  std::int16_t target_yaw_rate;          ///< [mrad/s]
};
constexpr int kRecordedTicks = 12 * config::kLoopRate;
constexpr int kTicksPerLine = 5;
std::array<RecordedTick, kRecordedTicks> g_recording{};
std::atomic<int> g_recorded{0};  ///< number of ticks since boot
std::atomic<std::uint32_t> g_last_tick_ms{0};
std::atomic<bool> g_armed_by_telnet{false};
std::atomic<float> g_drive_linear{0.0F};   ///< [m/s] used while armed by telnet
std::atomic<float> g_drive_angular{0.0F};  ///< [rad/s]
app::Mailbox<robot::balance::BalanceConfig> g_balance_config;
std::atomic<float> g_push{0.0F};  ///< motor command until g_push_end_ms
std::atomic<std::uint32_t> g_push_end_ms{0};
std::atomic<std::uint32_t> g_last_telnet_ms{0};  ///< time of the last byte from the telnet client

// --- Tasks
// ----------------------------------------------------------------------------------------

void applyMotors(const app::ControlOutput& out) {
  if (out.motors_enabled) {
    g_driver.enable();
    g_left_motor.set(out.left);
    g_right_motor.set(out.right);
  } else {
    g_left_motor.coast();
    g_right_motor.coast();
    g_driver.disable();
  }
}

/// Also records for 0.75 s after the motors were switched off, to see how the robot lands.
void record(const app::ControlOutput& out, const app::MotionCommand& command) {
  static int ticks_left = 0;
  const protocol::Telemetry& t = out.telemetry;
  if (t.state == protocol::RobotState::kBalancing) {
    ticks_left = 150;
  } else if (--ticks_left < 0) {
    ticks_left = 0;
    return;
  }
  const auto scaled = [](double value, double scale) {
    return static_cast<std::int16_t>(std::clamp(value * scale, -32767.0, 32767.0));
  };
  const int n = g_recorded;
  g_recording[n % kRecordedTicks] = {scaled(t.pitch * RAD_TO_DEG, 100.0),
                                     scaled(t.pitch_rate * RAD_TO_DEG, 10.0),
                                     scaled(t.yaw_rate * RAD_TO_DEG, 10.0),
                                     scaled(t.left_duty, 1000.0),
                                     scaled(t.right_duty, 1000.0),
                                     static_cast<std::int16_t>(t.left_ticks),
                                     static_cast<std::int16_t>(t.right_ticks),
                                     scaled(command.linear, 1000.0),
                                     scaled(command.angular, 1000.0)};
  g_recorded = n + 1;
}

/// A sensor whose accelerometer has jumped works again after a reset. This takes about 0.3 s, so it
/// is only done while the motors are off.
void restartDisagreeingImus(protocol::RobotState state) {
  static std::uint32_t last_ms = 0;
  if (state != protocol::RobotState::kDisarmed || !g_control.imusDisagree() ||
      millis() - last_ms < kImuRestartPeriodMs) {
    return;
  }
  g_mpu9250_ok = g_mpu9250.begin() == drivers::MpuStatus::kOk;
  esp_task_wdt_reset();
  g_mpu6050_ok = g_mpu6050.begin() == drivers::MpuStatus::kOk;
  esp_task_wdt_reset();
  ++g_imu_restarts;
  last_ms = millis();
}

std::optional<drivers::ImuReading> readImu(drivers::Mpu6xxx& imu, bool ok) {
  if (!ok) {
    return std::nullopt;
  }
  const auto reading = imu.read();
  return reading ? reading : imu.read();  // motor noise disturbs a few reads: try once more
}

/// Hard real-time path. Never logs or touches WiFi: anything that could block stays elsewhere.
[[noreturn]] void controlTask(void* /*unused*/) {
  esp_task_wdt_add(nullptr);
  TickType_t wake = xTaskGetTickCount();
  robot::balance::BalanceConfig balance_config;
  std::uint32_t balance_config_version = 0;
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(kControlPeriodMs));
    const std::uint32_t start = micros();

    app::SensorFrame frame;
    frame.time_us = start;
    frame.primary = readImu(g_mpu9250, g_mpu9250_ok);
    frame.secondary = readImu(g_mpu6050, g_mpu6050_ok);
    frame.left_ticks = g_left_count.update(g_left_pcnt.rawCount());
    frame.right_ticks = g_right_count.update(g_right_pcnt.rawCount());

    while (const auto request = g_requests.pop()) {
      g_acks.push(g_control.handle(request->message, request->sequence));
    }
    while (const auto request = g_telnet_requests.pop()) {
      g_telnet_acks.push(g_control.handle(request->message, request->sequence));
    }
    // Dead man's switch, for example when the WiFi fails. It is checked here so that it does not
    // depend on the Arduino loop.
    const std::uint32_t last_telnet_ms = g_last_telnet_ms;
    if (g_armed_by_telnet && millis() - last_telnet_ms > kTelnetTimeoutMs) {
      g_armed_by_telnet = false;
      g_control.handle(protocol::SetArmed{false}, 0);
    }

    const app::MotionTarget target = g_motion.read();
    // Not `start`: a message that arrived since then would seem to be 71 minutes old.
    const bool link_alive = target.received_any && micros() - target.last_rx_us < kLinkTimeoutUs;
    app::MotionCommand command =
        g_armed_by_telnet ? app::MotionCommand{g_drive_linear, g_drive_angular, true}
                          : app::MotionCommand{target.linear, target.angular, link_alive};
    if (static_cast<std::int32_t>(g_push_end_ms - millis()) > 0) {
      command.push = g_push;
    }
    if (g_balance_config.readIfNew(balance_config, balance_config_version)) {
      g_control.setBalanceConfig(balance_config);
    }
    const app::ControlOutput out = g_control.step(frame, command);
    applyMotors(out);
    record(out, command);
    g_telemetry.publish({out.telemetry, out.primary_sample, out.secondary_sample});

    g_control.reportTickDuration(micros() - start);
    g_last_tick_ms = millis();
    restartDisagreeingImus(out.telemetry.state);
    esp_task_wdt_reset();
  }
}

[[noreturn]] void commsTask(void* /*unused*/) {
  for (;;) {
    // If the control task ever hangs, the motors would keep running with its last command.
    const std::uint32_t last_tick_ms = g_last_tick_ms;
    if (millis() - last_tick_ms > kMaxControlStallMs) {
      g_driver.disable();
    }
    if (!g_ota_running) {  // the Pi must not arm the robot during an update
      g_comms.poll(micros());
    }
    vTaskDelay(pdMS_TO_TICKS(kCommsPeriodMs));
  }
}

// --- Telnet commands (Arduino loop only)
// ----------------------------------------------------------

void sendFromTelnet(const protocol::Message& message) {
  if (!g_telnet_requests.push({message, 0})) {
    g_log.error("command dropped, try again");
  }
}

void setArmedFromTelnet(bool armed, bool by_itself = false) {
  g_drive_linear = 0.0F;
  g_drive_angular = 0.0F;
  g_armed_by_telnet = armed;
  sendFromTelnet(protocol::SetArmed{armed, by_itself});
}

int g_streamed = -1;  ///< next tick to send, or -1 if not streaming

/// Sends the recorded ticks that were not sent yet: "REC <number> <9 values as hex per tick>...".
void streamRecording() {
  if (g_streamed < 0 || !g_telnet.connected()) {
    g_streamed = -1;
    return;
  }
  const int recorded = g_recorded;
  const bool live = g_telemetry.read().telemetry.state == protocol::RobotState::kBalancing;
  g_streamed = std::max(g_streamed, recorded - kRecordedTicks + kTicksPerLine);
  for (int lines = 0; lines < 12; ++lines) {
    const int count = std::min(kTicksPerLine, recorded - g_streamed);
    if (count <= 0 || (live && count < kTicksPerLine)) {
      return;
    }
    std::array<char, 220> line{};
    int used = std::snprintf(line.data(), line.size(), "REC %d ", g_streamed);
    for (int i = 0; i < count; ++i) {
      const RecordedTick& t = g_recording[(g_streamed + i) % kRecordedTicks];
      for (const std::int16_t value :
           {t.pitch, t.pitch_rate, t.yaw_rate, t.left, t.right, t.left_ticks, t.right_ticks,
            t.target_velocity, t.target_yaw_rate}) {
        used += std::snprintf(line.data() + used, line.size() - used, "%04x",
                              static_cast<unsigned>(static_cast<std::uint16_t>(value)));
      }
    }
    if (!g_telnet.send(robot::logging::Level::kInfo, line.data())) {
      return;  // try again in the next loop
    }
    g_streamed += count;
  }
}

/// The parameter with this name, or nullptr.
float* balanceParameter(robot::balance::BalanceConfig& c, std::string_view name) {
  const std::array<std::pair<std::string_view, float*>, 22> parameters{
      {{"pitch_kp", &c.pitch_gains.kp},
       {"pitch_ki", &c.pitch_gains.ki},
       {"pitch_kd", &c.pitch_gains.kd},
       {"vel_kp", &c.velocity_gains.kp},
       {"vel_ki", &c.velocity_gains.ki},
       {"yaw_kp", &c.yaw_rate_gains.kp},
       {"yaw_ki", &c.yaw_rate_gains.ki},
       {"max_vel", &c.max_velocity},
       {"max_acc", &c.speeding_up.acceleration},
       {"max_lean", &c.max_lean},
       {"max_yaw", &c.max_yaw_rate},
       {"yaw_acc", &c.max_yaw_acceleration},
       {"max_steer", &c.max_steering},
       {"lean_ff", &c.speeding_up.feedforward},
       {"lean_smooth", &c.lean_smoothing},
       {"vel_lag", &c.speeding_up.lag},
       {"brake_acc", &c.braking.acceleration},
       {"brake_ff", &c.braking.feedforward},
       {"brake_lag", &c.braking.lag},
       {"friction", &c.friction},
       {"stand_ki", &c.stand_pitch_ki},
       {"stand_fric", &c.stand_friction}}};
  for (const auto& [known, value] : parameters) {
    if (known == name) {
      return value;
    }
  }
  return nullptr;
}

void setBalanceParameter(const char* line) {
  static robot::balance::BalanceConfig config;
  std::array<char, 12> name{};
  float value = 0.0F;
  float* parameter = std::sscanf(line, "set %11s %f", name.data(), &value) == 2
                         ? balanceParameter(config, name.data())
                         : nullptr;
  if (parameter == nullptr || !std::isfinite(value) || value < 0.0F) {
    g_log.error("set: unknown parameter or bad value");
    return;
  }
  *parameter = value;
  g_balance_config.publish(config);
  g_log.info("set %s %.4f: ok", name.data(), static_cast<double>(value));
}

void handleTelnetLine(const char* line) {
  std::array<char, 8> word{};
  float kp = 0.0F;
  float ki = 0.0F;
  float kd = 0.0F;
  const int fields = std::sscanf(line, "%7s %f %f %f", word.data(), &kp, &ki, &kd);
  const std::string_view command{word.data()};
  if (command.empty() || command == "disarm") {
    setArmedFromTelnet(false);
  } else if (command == "arm" || command == "standup") {
    setArmedFromTelnet(true, command == "standup");
  } else if (command == "laydown") {
    setArmedFromTelnet(false, true);
  } else if (command == "drive" && fields == 3) {
    g_drive_linear = kp;
    g_drive_angular = ki;
  } else if (command == "push" && fields == 3) {
    g_push = kp;
    g_push_end_ms = millis() + static_cast<std::uint32_t>(std::clamp(ki, 0.0F, 200.0F));
  } else if (command == "stream") {
    // Continue after the last tick the client has, unless the robot was restarted since.
    const int recorded = g_recorded;
    const int wanted = fields == 2 ? static_cast<int>(kp) : 0;
    g_streamed =
        std::max(wanted > recorded ? 0 : wanted, recorded - kRecordedTicks + kTicksPerLine);
    g_log.info("stream from %d", g_streamed);
  } else if (command == "set") {
    setBalanceParameter(line);
  } else {
    g_log.info(
        "commands: arm, standup, laydown, disarm (or just Enter), drive <m/s> <rad/s>, push "
        "<command> <ms>, "
        "set <parameter> <value>, stream [tick]");
  }
}

void pollTelnetCommands() {
  static std::array<char, 64> line{};
  static std::size_t length = 0;

  while (const auto ack = g_telnet_acks.pop()) {
    g_log.info("%s: %s",
               ack->acked_type == protocol::MessageType::kSetArmed ? "arm/disarm" : "gains",
               ack->status == protocol::AckStatus::kOk ? "ok" : "REJECTED");
  }
  if (!g_telnet.connected()) {
    length = 0;
    if (g_armed_by_telnet) {
      setArmedFromTelnet(false);
      g_log.warn("telnet connection lost: disarmed");
    }
    return;
  }
  for (int c = g_telnet.read(); c >= 0; c = g_telnet.read()) {
    g_last_telnet_ms = millis();
    if (c == '\n') {
      line[length] = '\0';
      length = 0;
      handleTelnetLine(line.data());
    } else if (c != '\r' && (c != ' ' || length > 0) && length + 1 < line.size()) {
      line[length++] = static_cast<char>(c);
    }
  }
}

/// Only to telnet, not to g_log: at this rate it would flood the log on the Pi.
void sendStatusLine(const protocol::Telemetry& t) {
  if (!g_telnet.connected()) {
    return;
  }
  const float wheel_rate = 0.5F * (t.left_wheel_velocity + t.right_wheel_velocity);
  const float velocity = config::kWheelRadius * (wheel_rate + t.pitch_rate);
  std::array<char, 128> line{};
  std::snprintf(
      line.data(), line.size(),
      "%lu state %u pitch %+6.2f deg rate %+7.1f deg/s vel %+5.2f m/s motor %+5.2f %+5.2f "
      "faults 0x%02X",
      static_cast<unsigned long>(t.timestamp_us / 1000), static_cast<unsigned>(t.state),
      static_cast<double>(t.pitch * RAD_TO_DEG), static_cast<double>(t.pitch_rate * RAD_TO_DEG),
      static_cast<double>(velocity), static_cast<double>(t.left_duty),
      static_cast<double>(t.right_duty), t.faults);
  g_telnet.write(robot::logging::Level::kInfo, line.data());
}

// --- Start-up helpers
// -----------------------------------------------------------------------------

const char* stateName(protocol::RobotState state) {
  switch (state) {
    case protocol::RobotState::kDisarmed:
      return "disarmed";
    case protocol::RobotState::kArmed:
      return "armed, waiting to be upright";
    case protocol::RobotState::kBalancing:
      return "balancing";
    case protocol::RobotState::kFault:
      return "FAULT";
  }
  return "?";
}

bool beginImu(drivers::Mpu6xxx& imu, const char* name) {
  const drivers::MpuStatus status = imu.begin();
  if (status == drivers::MpuStatus::kOk) {
    g_log.info("%s ready (WHO_AM_I 0x%02X)", name, imu.whoAmI());
    return true;
  }
  g_log.error("%s at 0x%02X: %s (WHO_AM_I 0x%02X)", name, imu.address(),
              status == drivers::MpuStatus::kBusError ? "no answer" : "unexpected device",
              imu.whoAmI());
  return false;
}

void logI2cScan() {
  const auto result =
      robot::diagnostics::scanI2c([](std::uint8_t address) { return g_i2c.probe(address); });
  std::array<char, robot::logging::Logger::kMaxMessageLength> line{};
  int used = std::snprintf(line.data(), line.size(), "I2C scan: %u device(s)",
                           static_cast<unsigned>(result.count()));
  for (std::size_t i = 0; i < result.storedCount() && used > 0; ++i) {
    const auto offset = static_cast<std::size_t>(used);
    if (offset >= line.size()) {
      break;
    }
    used += std::snprintf(line.data() + offset, line.size() - offset, " 0x%02X", result.at(i));
  }
  g_log.info("%s", line.data());
}

void beginMotors() {
  g_standby.begin();
  for (auto* output : {&g_left_in1, &g_left_in2, &g_right_in1, &g_right_in2}) {
    output->begin();
  }
  g_left_pwm.begin();
  g_right_pwm.begin();
  g_left_motor.coast();
  g_right_motor.coast();
  g_driver.disable();
}

void beginEncoders() {
  if (!g_left_pcnt.begin() || !g_right_pcnt.begin()) {
    g_log.error("PCNT configuration failed");
  }
  g_left_count.reset(g_left_pcnt.rawCount());
  g_right_count.reset(g_right_pcnt.rawCount());
}

}  // namespace

void setup() {
  beginMotors();  // first: guarantee the motors are off

  g_log.addSink(g_telnet);
  g_log.addSink(g_protocol_log);
  ArduinoOTA.onStart([] { g_ota_running = true; });
  ArduinoOTA.onError([](ota_error_t /*error*/) { g_ota_running = false; });
  robot::telemetry::startWifi(robot::secrets::kWifiSsid, robot::secrets::kWifiPassword,
                              robot::secrets::kOtaPassword);
  g_telnet.begin();

  // UART0 belongs to the Pi link from here on; the delimiter discards boot-ROM output.
  g_uart.begin(static_cast<std::uint32_t>(config::kUartBaud));
  g_link.sendResync();

  g_i2c.begin();
  logI2cScan();
  g_mpu9250_ok = beginImu(g_mpu9250, "MPU-9250");
  g_mpu6050_ok = beginImu(g_mpu6050, "MPU-6050");
  beginEncoders();

  g_log.info("robot firmware ready (protocol v%u)", protocol::kProtocolVersion);
  if (!config::kAllParamsMeasured) {
    g_log.warn("config/robot_params.yaml still contains placeholder values");
  }

  esp_task_wdt_init(kWatchdogTimeoutS, true);
  xTaskCreatePinnedToCore(controlTask, "control", kControlStackBytes, nullptr, kControlPriority,
                          nullptr, kControlCore);
  xTaskCreatePinnedToCore(commsTask, "comms", kCommsStackBytes, nullptr, kCommsPriority, nullptr,
                          kCommsCore);
}

void loop() {
  static protocol::RobotState last_state = protocol::RobotState::kDisarmed;
  static std::uint16_t last_faults = 0;
  static std::uint32_t last_stats_ms = 0;
  static std::uint32_t last_status_ms = 0;

  pollTelnetCommands();  // before poll(), so that a lost connection is noticed first
  g_telnet.poll();

  const protocol::Telemetry telemetry = g_telemetry.read().telemetry;
  // Writing the flash stalls the control task: accept updates only while the motors are off.
  if (telemetry.state == protocol::RobotState::kDisarmed ||
      telemetry.state == protocol::RobotState::kFault) {
    ArduinoOTA.handle();
  }
  if (telemetry.state != last_state) {
    g_log.info("state: %s", stateName(telemetry.state));
    last_state = telemetry.state;
  }
  if (telemetry.faults != last_faults) {
    g_log.warn("faults: 0x%04X", telemetry.faults);
    last_faults = telemetry.faults;
  }
  if (millis() - last_status_ms >= kStatusPeriodMs) {
    last_status_ms = millis();
    sendStatusLine(telemetry);
  }
  streamRecording();
  if (millis() - last_stats_ms >= kStatsPeriodMs) {
    last_stats_ms = millis();
    const auto& rx = g_link.rxStats();
    g_log.info(
        "link: %lu ok, %lu crc, %lu cobs, %lu other, %lu lost; max loop %u us; WiFi %d dBm",
        static_cast<unsigned long>(rx.frames_ok), static_cast<unsigned long>(rx.crc_errors),
        static_cast<unsigned long>(rx.cobs_errors), static_cast<unsigned long>(rx.other_errors),
        static_cast<unsigned long>(g_link.rxLost()), telemetry.max_loop_time_us, WiFi.RSSI());
    const app::TelemetrySnapshot snapshot = g_telemetry.read();
    const auto tilt = [](const std::optional<protocol::ImuSample>& sample) {
      return sample
                 ? static_cast<double>(std::atan2(-sample->accel[0], sample->accel[2])) * RAD_TO_DEG
                 : NAN;
    };
    g_log.info("tilt: MPU-9250 %+.1f, MPU-6050 %+.1f deg; IMU restarts: %d",
               tilt(snapshot.primary_sample), tilt(snapshot.secondary_sample),
               g_imu_restarts.load());
  }
  delay(20);
}
