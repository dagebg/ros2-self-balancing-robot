// Controller tests: sign conventions first, then closed-loop behaviour against the
// WheeledPendulum plant with noisy, biased, delayed sensors and quantized encoders.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "balance_core/balance_controller.hpp"
#include "balance_core/lay_down.hpp"
#include "closed_loop.hpp"

namespace {

namespace rb = robot::balance;
using rb::degToRad;
using rb::SafetyState;
using rb::testing::ClosedLoop;

constexpr float kDt = 0.005F;

rb::BalanceInput input(float pitch, float pitch_rate = 0.0F) {
  rb::BalanceInput in;
  in.pitch = pitch;
  in.pitch_rate = pitch_rate;
  in.dt = kDt;
  return in;
}

// --- Sign conventions and limits -----------------------------------------------------------------

TEST(BalanceControllerTest, TiltingForwardsDrivesForwards) {
  rb::BalanceController controller;
  const auto out = controller.update(input(degToRad(5.0F)));
  EXPECT_GT(out.left, 0.0F);
  EXPECT_GT(out.right, 0.0F);
  EXPECT_FLOAT_EQ(out.left, out.right);
}

TEST(BalanceControllerTest, FallingBackwardsDrivesBackwards) {
  rb::BalanceController controller;
  const auto out = controller.update(input(degToRad(-2.0F), -0.5F));
  EXPECT_LT(out.left, 0.0F);
}

TEST(BalanceControllerTest, CounterClockwiseTurnSpeedsUpRightWheel) {
  rb::BalanceController controller;
  auto in = input(0.0F);
  in.target_yaw_rate = 1.0F;
  rb::BalanceOutput out{};
  for (int i = 0; i < 50; ++i) {
    out = controller.update(in);
  }
  EXPECT_GT(out.right, out.left);
}

TEST(BalanceControllerTest, ForwardCommandLeansForwards) {
  rb::BalanceController controller;
  auto in = input(0.0F);
  in.target_velocity = 0.2F;
  rb::BalanceOutput out{};
  for (int i = 0; i < 50; ++i) {
    out = controller.update(in);
  }
  EXPECT_GT(out.target_pitch, 0.0F);
  EXPECT_LE(out.target_pitch, controller.config().max_lean);
}

TEST(BalanceControllerTest, CommandsAreRampedAndClamped) {
  rb::BalanceController controller;
  auto in = input(0.0F);
  in.target_velocity = 5.0F;  // far above max_velocity
  const auto first = controller.update(in);
  EXPECT_NEAR(first.ramped_velocity, controller.config().speeding_up.acceleration * kDt, 1e-6F);
  for (int i = 0; i < 1000; ++i) {
    controller.update(in);
  }
  EXPECT_FLOAT_EQ(controller.update(in).ramped_velocity, controller.config().max_velocity);
}

TEST(BalanceControllerTest, BalanceHasPriorityOverSteering) {
  rb::BalanceController controller;
  auto in = input(degToRad(30.0F));  // saturates the pitch loop
  in.target_yaw_rate = 2.0F;
  rb::BalanceOutput out{};
  for (int i = 0; i < 100; ++i) {
    out = controller.update(in);
  }
  EXPECT_FLOAT_EQ(out.left, 1.0F);
  EXPECT_FLOAT_EQ(out.right, 1.0F);  // no headroom left for turning
}

TEST(BalanceControllerTest, NonFiniteCommandsAreTreatedAsZero) {
  rb::BalanceController controller;
  auto in = input(0.0F);
  in.target_velocity = std::numeric_limits<float>::quiet_NaN();
  in.target_yaw_rate = std::numeric_limits<float>::infinity();
  const auto out = controller.update(in);
  EXPECT_TRUE(std::isfinite(out.left));
  EXPECT_FLOAT_EQ(out.ramped_velocity, 0.0F);
}

TEST(BalanceControllerTest, LeansAtOnceForTheCommandedAcceleration) {
  rb::BalanceConfig config;
  config.speeding_up.feedforward = 1.0F;
  config.lean_smoothing = 0.0F;
  rb::BalanceController controller(config);
  auto in = input(0.0F);
  in.target_velocity = 0.2F;
  const float expected = config.speeding_up.acceleration / rb::kGravity;
  EXPECT_NEAR(controller.update(in).target_pitch, expected, 0.002F);
}

TEST(BalanceControllerTest, OvercomesFrictionInBothDirections) {
  rb::BalanceConfig config;
  config.friction = 0.0F;
  rb::BalanceController plain(config);
  config.friction = 0.05F;
  rb::BalanceController controller(config);
  for (const float pitch : {degToRad(3.0F), degToRad(-3.0F)}) {
    const float without = plain.update(input(pitch)).left;
    EXPECT_NEAR(controller.update(input(pitch)).left, without + std::copysign(0.05F, pitch), 1e-5F);
  }
}

TEST(BalanceControllerTest, IsSoftWhileStandingAndSharpAfterAPushOrACommand) {
  rb::BalanceController controller;
  const auto run = [&](const rb::BalanceInput& in, float seconds) {
    for (float t = 0.0F; t < seconds; t += in.dt) {
      (void)controller.update(in);
    }
  };
  const auto calm = input(0.0F);
  EXPECT_FLOAT_EQ(controller.sharpness(), 1.0F);
  run(calm, 0.4F);
  EXPECT_FLOAT_EQ(controller.sharpness(), 1.0F);
  run(calm, 0.8F);
  EXPECT_FLOAT_EQ(controller.sharpness(), 0.0F);

  auto push = calm;
  push.pitch_rate = degToRad(60.0F);
  auto drive = calm;
  drive.target_velocity = -0.2F;
  auto turn = calm;
  turn.target_yaw_rate = 1.0F;
  for (const auto& busy : {push, drive, turn}) {
    run(busy, 0.08F);
    EXPECT_FLOAT_EQ(controller.sharpness(), 1.0F);
    run(calm, 3.0F);
    EXPECT_FLOAT_EQ(controller.sharpness(), 0.0F);
  }
  controller.reset();
  EXPECT_FLOAT_EQ(controller.sharpness(), 1.0F);
}

TEST(BalanceControllerTest, ChangesBetweenSoftAndSharpWithoutAJump) {
  rb::BalanceController controller;
  auto in = input(degToRad(0.5F));
  float previous = controller.update(in).left;
  for (int i = 0; i < 1000; ++i) {
    in.pitch_rate = degToRad(i == 500 ? 55.0F : 0.0F);  // only one tick, back to calm after it
    const float command = controller.update(in).left;
    if (i != 500 && i != 501) {
      EXPECT_NEAR(command, previous, 0.005F) << i;
    }
    previous = command;
  }
}

TEST(BalanceControllerTest, DoesNotOvershootIfItMayFollowTheRampLater) {
  const auto peak = [](float velocity_lag) {
    rb::BalanceConfig config;
    config.speeding_up.lag = velocity_lag;
    rb::testing::ClosedLoop loop({}, config);
    loop.calibrate();
    EXPECT_TRUE(loop.armAndStart());
    float highest = 0.0F;
    for (int i = 0; i < 600; ++i) {
      loop.tick(0.4F, 0.0F);
      highest = std::max(highest, loop.plant().state().velocity);
    }
    EXPECT_NEAR(loop.plant().state().velocity, 0.4F, 0.05F);
    return highest;
  };
  EXPECT_GT(peak(0.0F), 0.48F);
  EXPECT_LT(peak(0.5F), 0.44F);
}

TEST(BalanceControllerTest, DrivingValuesDoNotChangeHowItLiesDown) {
  const auto reverse = [](const rb::SpeedResponse& driving) {
    rb::BalanceConfig config;
    config.speeding_up = driving;
    config.braking = driving;
    rb::testing::ClosedLoop loop({}, config);
    loop.calibrate();
    EXPECT_TRUE(loop.armAndStart());
    loop.run(3.0F);
    const rb::LayDownConfig lay_down;
    for (float t = 0.0F; t < lay_down.reverse_time; t += kDt) {
      loop.tick(-lay_down.reverse_speed, 0.0F, true);
    }
    return loop.plant().state();
  };
  const auto slow = reverse({0.3F, 0.0F, 1.0F});
  const auto fast = reverse({2.0F, 1.0F, 0.0F});
  EXPECT_FLOAT_EQ(slow.velocity, fast.velocity);
  EXPECT_FLOAT_EQ(slow.pitch, fast.pitch);
  EXPECT_LT(fast.velocity, -0.2F);  // enough room for the motors to brake the fall
}

TEST(BalanceControllerTest, LiesDownWithTheSameSpeedWhileDriving) {
  const auto speed_before_the_landing = [](float driving) {
    rb::testing::ClosedLoop loop;
    loop.calibrate();
    EXPECT_TRUE(loop.armAndStart());
    loop.run(3.0F, driving);
    rb::LayDown lay_down;
    lay_down.start();
    float last_angle = loop.plant().state().left_wheel_angle;
    for (int i = 0; i < 1000 && !lay_down.lowering(); ++i) {
      loop.tick(lay_down.targetVelocity(), 0.0F, lay_down.reversing());
      const auto& state = loop.plant().state();
      lay_down.update(state.pitch, state.pitch_rate, (state.left_wheel_angle - last_angle) / kDt,
                      kDt);
      last_angle = state.left_wheel_angle;
    }
    EXPECT_TRUE(lay_down.lowering());
    return loop.plant().state().velocity;
  };
  const float standing = speed_before_the_landing(0.0F);
  EXPECT_LT(standing, -0.2F);
  EXPECT_NEAR(speed_before_the_landing(0.5F), standing, 0.04F);
  EXPECT_NEAR(speed_before_the_landing(-0.5F), standing, 0.04F);
}

TEST(BalanceControllerTest, ConfigCanBeChangedWhileRunning) {
  rb::BalanceController controller;
  auto in = input(0.0F);
  in.target_velocity = 1.0F;
  rb::BalanceConfig config;
  config.max_velocity = 0.4F;
  config.speeding_up.acceleration = 100.0F;
  config.pitch_gains.kp = 5.0F;
  controller.setConfig(config);
  EXPECT_FLOAT_EQ(controller.update(in).ramped_velocity, 0.4F);
  EXPECT_FLOAT_EQ(controller.gains(rb::Loop::kPitch).kp, 5.0F);
}

TEST(BalanceControllerTest, GainsCanBeChangedPerLoop) {
  rb::BalanceController controller;
  controller.setGains(rb::Loop::kVelocity, {1.0F, 2.0F, 3.0F});
  EXPECT_FLOAT_EQ(controller.gains(rb::Loop::kVelocity).ki, 2.0F);
  EXPECT_FLOAT_EQ(controller.gains(rb::Loop::kPitch).kp, controller.config().pitch_gains.kp);
}

// --- Closed loop
// -----------------------------------------------------------------------------------

class ClosedLoopTest : public ::testing::Test {
 protected:
  void SetUp() override {
    loop.calibrate();
    ASSERT_TRUE(loop.armAndStart());
  }
  ClosedLoop loop;
};

TEST_F(ClosedLoopTest, StaysUpright) {
  loop.run(10.0F);
  EXPECT_EQ(loop.safety().state(), SafetyState::kBalancing);
  EXPECT_LT(loop.maxAbsPitch(), degToRad(2.0F));
  EXPECT_LT(std::fabs(loop.plant().state().x), 0.2F);  // does not wander off
}

TEST_F(ClosedLoopTest, RecoversFromInitialTilt) {
  loop.plant().push(0.15F);  // starts falling forwards
  loop.run(3.0F);
  EXPECT_EQ(loop.safety().state(), SafetyState::kBalancing);
  EXPECT_LT(std::fabs(loop.plant().state().pitch), degToRad(0.5F));
  EXPECT_LT(std::fabs(loop.plant().state().velocity), 0.05F);
}

TEST_F(ClosedLoopTest, RejectsAPush) {
  loop.run(1.0F);
  loop.resetMaxAbsPitch();
  loop.plant().push(-0.6F);  // shove backwards
  loop.run(3.0F);
  EXPECT_EQ(loop.safety().state(), SafetyState::kBalancing);
  EXPECT_LT(loop.maxAbsPitch(), degToRad(15.0F));
  EXPECT_LT(std::fabs(loop.plant().state().pitch), degToRad(1.0F));
}

TEST_F(ClosedLoopTest, TracksForwardVelocity) {
  loop.run(5.0F, 0.15F, 0.0F);
  EXPECT_NEAR(loop.plant().state().velocity, 0.15F, 0.03F);
  EXPECT_GT(loop.plant().state().x, 0.4F);
  loop.run(4.0F, 0.0F, 0.0F);
  EXPECT_NEAR(loop.plant().state().velocity, 0.0F, 0.03F);
  EXPECT_EQ(loop.safety().state(), SafetyState::kBalancing);
}

TEST_F(ClosedLoopTest, TurnsOnTheSpot) {
  loop.run(3.0F, 0.0F, 1.0F);
  EXPECT_NEAR(loop.plant().state().yaw_rate, 1.0F, 0.2F);
  EXPECT_LT(std::fabs(loop.plant().state().velocity), 0.05F);
  EXPECT_EQ(loop.safety().state(), SafetyState::kBalancing);
}

TEST(ClosedLoopFailureTest, MotorsTooWeakEndInTiltFaultNotRunaway) {
  rb::sim::PendulumParams weak;
  // Balancing near upright needs surprisingly little torque (about 0.01 N m holds 1.5 deg), so
  // the motors must be far weaker than that, and the push strong, for the robot to fall.
  weak.stall_torque = 0.001F;
  ClosedLoop loop({}, {}, {}, weak);
  loop.calibrate();
  ASSERT_TRUE(loop.armAndStart());
  loop.plant().push(1.0F);
  loop.run(3.0F);
  EXPECT_EQ(loop.safety().state(), SafetyState::kFault);
  EXPECT_EQ(loop.safety().faults(), rb::fault::kTiltLimit);
  EXPECT_FLOAT_EQ(loop.lastCommand().left, 0.0F);  // motors off after the fault
}

struct Variant {
  float mass;
  float com_height;
  float stall_torque;
};

class RobustnessTest : public ::testing::TestWithParam<Variant> {};

// The centre of mass is only estimated and the motors vary; the default gains must cope with a
// range.
TEST_P(RobustnessTest, DefaultGainsBalanceDespiteParameterError) {
  const Variant v = GetParam();
  rb::sim::PendulumParams params;
  params.body_mass = v.mass;
  params.com_height = v.com_height;
  params.stall_torque = v.stall_torque;
  params.body_inertia = v.mass * (4.0F * v.com_height * v.com_height + 0.01F) / 12.0F;
  ClosedLoop loop({}, {}, {}, params);
  loop.calibrate();
  ASSERT_TRUE(loop.armAndStart());
  loop.plant().push(0.5F);
  loop.run(4.0F, 0.1F, 0.5F);
  EXPECT_EQ(loop.safety().state(), SafetyState::kBalancing);
  EXPECT_LT(loop.maxAbsPitch(), degToRad(15.0F));
}

INSTANTIATE_TEST_SUITE_P(MassComTorque, RobustnessTest,
                         ::testing::Values(Variant{0.70F, 0.040F, 0.08F},
                                           Variant{0.70F, 0.075F, 0.14F},
                                           Variant{0.95F, 0.040F, 0.14F},
                                           Variant{0.95F, 0.075F, 0.08F},
                                           Variant{0.80F, 0.055F, 0.11F}));

}  // namespace
