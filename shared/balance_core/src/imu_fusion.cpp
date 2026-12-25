#include "balance_core/imu_fusion.hpp"

#include <cmath>

namespace robot::balance {

namespace {

Vec3 average(const Vec3& a, const Vec3& b) noexcept {
  return {0.5F * (a.x + b.x), 0.5F * (a.y + b.y), 0.5F * (a.z + b.z)};
}

bool agree(const Vec3& a, const Vec3& b, float tolerance) noexcept {
  return std::fabs(a.x - b.x) <= tolerance && std::fabs(a.y - b.y) <= tolerance &&
         std::fabs(a.z - b.z) <= tolerance;
}

}  // namespace

std::optional<ImuSampleBody> ImuFusion::update(const std::optional<ImuSampleBody>& primary,
                                               const std::optional<ImuSampleBody>& secondary,
                                               float dt) noexcept {
  if (!primary || !secondary) {
    disagreement_duration_ = 0.0F;
    disagreement_ = false;
    accel_difference_ = {};
    fast_accel_difference_ = {};
    return primary ? primary : secondary;
  }

  const auto follow = [&](Vec3& average, float time) {
    const float alpha = dt / (time + dt);
    average.x += alpha * (primary->accel.x - secondary->accel.x - average.x);
    average.y += alpha * (primary->accel.y - secondary->accel.y - average.y);
    average.z += alpha * (primary->accel.z - secondary->accel.z - average.z);
  };
  follow(accel_difference_, config_.accel_average_time);
  follow(fast_accel_difference_, config_.accel_reaction_time);

  if (agree(primary->gyro, secondary->gyro, config_.gyro_tolerance)) {
    disagreement_duration_ = 0.0F;
    disagreement_ = false;
  } else {
    disagreement_duration_ += dt;
    disagreement_ = disagreement_duration_ >= config_.disagreement_time;
  }

  if (disagreement_ || tiltDisagreement()) {  // the secondary is not to be trusted at all
    return primary;
  }
  const bool jump = !agree(fast_accel_difference_, {}, config_.accel_tolerance);
  return ImuSampleBody{jump ? primary->accel : average(primary->accel, secondary->accel),
                       average(primary->gyro, secondary->gyro)};
}

bool ImuFusion::tiltDisagreement() const noexcept {
  return !agree(accel_difference_, {}, config_.accel_tolerance);
}

}  // namespace robot::balance
