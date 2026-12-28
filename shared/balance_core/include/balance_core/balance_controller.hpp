#pragma once

/// @file
/// Cascaded balance and motion controller.

#include <cstdint>

#include "balance_core/filters.hpp"
#include "balance_core/math.hpp"
#include "balance_core/pid.hpp"

namespace robot::balance {

/// Controller loops with tunable gains.
enum class Loop : std::uint8_t { kPitch = 0, kVelocity = 1, kYawRate = 2 };

/// How the speed follows a command.
struct SpeedResponse {
  float acceleration = 0.7F;  ///< [m/s^2] ramp
  float feedforward = 0.7F;   ///< lean at once for the acceleration of the ramp (1 = a / g)
  float lag = 0.4F;           ///< [s] the robot leans first and follows the ramp this much later
};

struct BalanceConfig {
  // Tuned on the robot with tools/tune.py. Seven times higher pitch gains work on the
  // WheeledPendulum model, but make the real robot oscillate.
  PidGains pitch_gains{4.0F, 26.0F, 0.05F};    ///< pitch error [rad] -> motor command
  PidGains velocity_gains{0.3F, 0.1F, 0.0F};   ///< velocity error [m/s] -> lean angle [rad]
  PidGains yaw_rate_gains{0.12F, 0.4F, 0.0F};  ///< yaw-rate error [rad/s] -> steering command

  float max_lean = degToRad(10.0F);    ///< [rad] largest lean the velocity loop may request
  float max_velocity = 0.5F;           ///< [m/s] commands are clamped to this
  float max_yaw_rate = 2.0F;           ///< [rad/s]
  float max_yaw_acceleration = 6.0F;   ///< [rad/s^2] yaw-rate command ramp
  float max_steering = 0.3F;           ///< largest share of the motor command used for turning
  float velocity_filter_time = 0.05F;  ///< [s] low-pass on the measured forward velocity
  SpeedResponse speeding_up;
  SpeedResponse braking{0.9F, 0.85F, 0.3F};
  SpeedResponse lying_down{0.5F, 0.5F, 0.0F};  ///< the landing was tuned with the speed it gives
  float lean_smoothing = 0.3F;  ///< [s] low-pass on that lean, so that short commands do not jerk
  float friction = 0.04F;       ///< motor command that overcomes the gearbox friction

  // Standing still needs less, otherwise the play in the gearbox makes the robot tremble.
  float stand_pitch_ki = 14.0F;  ///< replaces pitch_gains.ki
  float stand_friction = 0.02F;  ///< replaces friction
  float push_rate = 0.87F;       ///< [rad/s] a faster tilt is a push
  float push_velocity = 0.12F;   ///< [m/s] standing still is slower than this
};

struct BalanceInput {
  float pitch = 0.0F;             ///< [rad], positive = nose down
  float pitch_rate = 0.0F;        ///< [rad/s]
  float yaw_rate = 0.0F;          ///< [rad/s], counter-clockwise positive
  float forward_velocity = 0.0F;  ///< [m/s] over ground (see Odometry)
  float target_velocity = 0.0F;   ///< [m/s] commanded
  float target_yaw_rate = 0.0F;   ///< [rad/s] commanded
  bool lying_down = false;        ///< drives backwards to lie down
  float dt = 0.0F;                ///< [s] since the previous update
};

struct BalanceOutput {
  float left = 0.0F;             ///< Motor command in [-1, 1], positive drives forwards.
  float right = 0.0F;            ///< Motor command in [-1, 1], positive drives forwards.
  float target_pitch = 0.0F;     ///< [rad] lean requested by the velocity loop
  float ramped_velocity = 0.0F;  ///< [m/s] velocity setpoint after ramping
  float ramped_yaw_rate = 0.0F;  ///< [rad/s] yaw-rate setpoint after ramping
};

/// Three PID loops in a cascade:
///
/// ```text
/// v_cmd -> ramp -> [velocity PID] -> target pitch -> [pitch PID] -> u ----+--> left  = u - s
/// w_cmd -> ramp -> [yaw-rate PID] -----------------------------> s ------+--> right = u + s
/// ```
///
/// To move forwards the robot must first lean forwards; the velocity loop therefore commands a
/// lean angle and the inner pitch loop, running on the gyroscope rate for its D term, produces the
/// common motor command. Steering is added differentially and is reduced first when the motors
/// saturate, because balance has priority.
///
/// While the robot stands still, softer values apply. A command or a push brings the full ones back
/// at once.
class BalanceController {
 public:
  BalanceController() noexcept : BalanceController(BalanceConfig{}) {}
  explicit BalanceController(const BalanceConfig& config) noexcept;

  BalanceOutput update(const BalanceInput& input) noexcept;

  /// Clears integrators, filters and ramps. Call when balancing (re)starts.
  void reset() noexcept;

  void setGains(Loop loop, const PidGains& gains) noexcept;
  /// Changes all parameters without disturbing the running loops.
  void setConfig(const BalanceConfig& config) noexcept;
  [[nodiscard]] PidGains gains(Loop loop) const noexcept;
  [[nodiscard]] const BalanceConfig& config() const noexcept { return config_; }
  /// 0 = the values for standing still, 1 = the full ones.
  [[nodiscard]] float sharpness() const noexcept { return sharpness_; }

 private:
  [[nodiscard]] const SpeedResponse& speedResponse(float command, bool lying_down) const noexcept;
  void updateSharpness(bool busy, float dt) noexcept;

  BalanceConfig config_;
  Pid pitch_pid_;
  Pid velocity_pid_;
  Pid yaw_rate_pid_;
  SlewRateLimiter velocity_ramp_;
  SlewRateLimiter yaw_rate_ramp_;
  LowPassFilter velocity_filter_;
  float expected_velocity_ = 0.0F;    ///< [m/s] the ramp as the robot can follow it
  float smooth_acceleration_ = 0.0F;  ///< [m/s^2]
  float sharpness_ = 1.0F;
  float calm_time_ = 0.0F;  ///< [s]
};

}  // namespace robot::balance
