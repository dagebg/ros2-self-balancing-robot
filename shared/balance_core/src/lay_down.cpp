#include "balance_core/lay_down.hpp"

#include <algorithm>
#include <cmath>

namespace robot::balance {

void LayDown::start() noexcept {
  if (phase_ == Phase::kOff || phase_ == Phase::kDone) {
    phase_ = Phase::kReversing;
    time_ = 0.0F;
  }
}

void LayDown::update(float pitch, float pitch_rate, float wheel_rate, float dt) noexcept {
  time_ += dt;
  if (phase_ == Phase::kReversing && time_ > config_.reverse_time) {
    phase_ = Phase::kLowering;
    time_ = 0.0F;
  }
  if (phase_ != Phase::kLowering) {
    return;
  }
  if (pitch > config_.edge - config_.margin || time_ > config_.timeout) {
    phase_ = Phase::kDone;
    return;
  }
  // Planned pitch: a smooth step from upright to the edge.
  const float s = std::min(1.0F, time_ / config_.lower_time);
  const float planned = config_.edge * s * s * (3.0F - 2.0F * s);
  const float planned_rate = config_.edge * 6.0F * s * (1.0F - s) / config_.lower_time;
  const float planned_acceleration =
      time_ < config_.lower_time
          ? config_.edge * 6.0F * (1.0F - 2.0F * s) / (config_.lower_time * config_.lower_time)
          : 0.0F;
  command_ = std::clamp(
      config_.hold_command * std::sin(planned) - config_.turn_command * planned_acceleration +
          wheel_rate / config_.no_load_speed + config_.pitch_gain * (pitch - planned) +
          config_.pitch_rate_gain * (pitch_rate - planned_rate),
      -1.0F, 1.0F);
}

}  // namespace robot::balance
