#pragma once

#include <cstdint>

#include "balance_core/math.hpp"

namespace robot::balance {

/// Found by a search on a model that was fitted to seven recorded landings of the real robot.
struct LayDownConfig {
  float still_wheel_rate = 2.5F;       ///< [rad/s] it first stops until it is slower than this
  float still_pitch = degToRad(3.0F);  ///< [rad] and stands this upright
  float still_time = 0.7F;             ///< [s] for this long, also counted before start()
  float stop_timeout = 3.0F;           ///< [s] then it lies down anyway
  float reverse_speed = 0.32F;         ///< [m/s] so that the motors have room to brake the fall
  float reverse_time = 0.7F;           ///< [s] including the acceleration
  float lower_time = 0.34F;            ///< [s] from the start of the lean to the edge
  float edge = degToRad(27.0F);        ///< [rad] pitch at which the robot rests on its front edge
  float margin = degToRad(2.0F);       ///< [rad] motors off this much earlier
  float timeout = 0.64F;               ///< [s] motors off after this time in any case
  float hold_command = 0.3F;      ///< motor command per sin(pitch) that carries the leaning body
  float turn_command = 0.0098F;   ///< motor command per rad/s^2 of planned pitch acceleration
  float speed_command = 0.0375F;  ///< motor command per rad/s of wheel speed
  float pitch_gain = 5.0F;        ///< motor command per rad behind the planned pitch
  float pitch_rate_gain = 0.1F;   ///< motor command per rad/s
};

/// Lays the balancing robot down on its front edge, the reverse of standing up: it stops, drives
/// backwards, leans forwards and accelerates forwards meanwhile, which brakes the fall.
class LayDown {
 public:
  explicit LayDown(const LayDownConfig& config = {}) noexcept : config_(config) {}

  void start() noexcept;
  void stop() noexcept { phase_ = Phase::kOff; }

  /// Advances by one control tick.
  /// @param wheel_rate  Mean wheel speed relative to the chassis [rad/s].
  void update(float pitch, float pitch_rate, float wheel_rate, float dt) noexcept;

  /// Comes to a stop first, otherwise it does not reach the speed it needs for the landing.
  [[nodiscard]] bool stopping() const noexcept { return phase_ == Phase::kStopping; }
  /// The balance controller still runs, with targetVelocity().
  [[nodiscard]] bool reversing() const noexcept { return phase_ == Phase::kReversing; }
  /// command() replaces the balance controller, and the tilt limit must not apply.
  [[nodiscard]] bool lowering() const noexcept { return phase_ == Phase::kLowering; }
  /// Lies on the edge or gave up: switch the motors off.
  [[nodiscard]] bool done() const noexcept { return phase_ == Phase::kDone; }

  [[nodiscard]] float targetVelocity() const noexcept {
    return reversing() ? -config_.reverse_speed : 0.0F;
  }
  [[nodiscard]] float command() const noexcept { return command_; }

 private:
  enum class Phase : std::uint8_t { kOff, kStopping, kReversing, kLowering, kDone };

  LayDownConfig config_;
  Phase phase_ = Phase::kOff;
  float time_ = 0.0F;         ///< [s] in this phase
  float still_time_ = 0.0F;   ///< [s] without moving
  float start_pitch_ = 0.0F;  ///< [rad] when the lowering began
  float command_ = 0.0F;
};

}  // namespace robot::balance
