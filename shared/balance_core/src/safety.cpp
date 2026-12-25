#include "balance_core/safety.hpp"

#include <cmath>

namespace robot::balance {

bool SafetyStateMachine::requestArm(bool stand_up) noexcept {
  switch (state_) {
    case SafetyState::kDisarmed:
      if (!imu_ok_) {
        return false;
      }
      state_ = SafetyState::kArmed;
      stand_up_ = stand_up;
      upright_time_ = 0.0F;
      return true;
    case SafetyState::kArmed:
    case SafetyState::kBalancing:
      return true;
    case SafetyState::kFault:
      return false;
  }
  return false;
}

void SafetyStateMachine::requestDisarm() noexcept {
  state_ = SafetyState::kDisarmed;
  faults_ = 0;
  upright_time_ = 0.0F;
}

void SafetyStateMachine::enterFault(std::uint16_t fault) noexcept {
  faults_ |= fault;
  state_ = SafetyState::kFault;
}

SafetyUpdate SafetyStateMachine::update(float pitch, bool imu_ok, float dt) noexcept {
  imu_ok_ = imu_ok && std::isfinite(pitch);
  SafetyUpdate result;

  switch (state_) {
    case SafetyState::kDisarmed:
    case SafetyState::kFault:
      break;

    case SafetyState::kArmed:
      if (!imu_ok_) {
        enterFault(fault::kImuFailure);
        break;
      }
      upright_time_ = std::fabs(pitch) < (stand_up_ ? config_.rest_tilt : config_.start_tilt)
                          ? upright_time_ + dt
                          : 0.0F;
      if (upright_time_ >= config_.start_hold_time) {
        state_ = SafetyState::kBalancing;
        balancing_time_ = 0.0F;
        result.started_balancing = true;
      }
      break;

    case SafetyState::kBalancing:
      balancing_time_ += dt;
      if (!imu_ok_) {
        enterFault(fault::kImuFailure);
      } else if (std::fabs(pitch) > config_.fall_tilt &&
                 !(stand_up_ && balancing_time_ < config_.stand_up_time)) {
        enterFault(fault::kTiltLimit);
      }
      break;
  }

  result.state = state_;
  return result;
}

}  // namespace robot::balance
