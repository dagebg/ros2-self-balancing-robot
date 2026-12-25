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
    return primary ? primary : secondary;
  }

  const float alpha = dt / (config_.accel_average_time + dt);
  accel_difference_.x += alpha * (primary->accel.x - secondary->accel.x - accel_difference_.x);
  accel_difference_.y += alpha * (primary->accel.y - secondary->accel.y - accel_difference_.y);
  accel_difference_.z += alpha * (primary->accel.z - secondary->accel.z - accel_difference_.z);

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
  return ImuSampleBody{primary->accel, average(primary->gyro, secondary->gyro)};
}

bool ImuFusion::tiltDisagreement() const noexcept {
  return !agree(accel_difference_, {}, config_.accel_tolerance);
}

}  // namespace robot::balance
