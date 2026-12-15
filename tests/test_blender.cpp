// Blended motion: limits respected, no overshoot, new targets blend in.
#include <gtest/gtest.h>

#include <cmath>

#include "stewart/blender.hpp"

using namespace stewart;

namespace {

constexpr double kDt = 0.001;

struct Trace {
  double max_speed{0.0};
  double max_accel{0.0};
  double max_position{-1e9};
  int steps{0};
};

// Runs until at target (or max_steps) and records the x-axis motion.
Trace run(PoseBlender& blender, int max_steps) {
  Trace trace;
  double previous_v = blender.velocity().x;
  for (; trace.steps < max_steps && !blender.atTarget(); ++trace.steps) {
    const Pose p = blender.step(kDt);
    const double v = blender.velocity().x;
    trace.max_speed = std::max(trace.max_speed, std::abs(v));
    trace.max_accel = std::max(trace.max_accel, std::abs(v - previous_v) / kDt);
    trace.max_position = std::max(trace.max_position, p.x);
    previous_v = v;
  }
  return trace;
}

}  // namespace

TEST(Blender, ReachesTargetWithinLimitsAndWithoutOvershoot) {
  PoseBlender blender;
  Pose target;
  target.x = 0.05;
  blender.setTarget(target);
  const Trace trace = run(blender, 10000);

  ASSERT_TRUE(blender.atTarget());
  EXPECT_DOUBLE_EQ(blender.setpoint().x, 0.05);
  const auto& limits = MotionLimits::defaults();
  EXPECT_LE(trace.max_speed, limits.max_velocity[0] + 1e-12);
  EXPECT_LE(trace.max_accel, limits.max_acceleration[0] * (1.0 + 1e-9));
  EXPECT_LE(trace.max_position, 0.05 + 1e-12);
  // Trapezoid: 0.05 m at 0.1 m/s with 1 m/s^2 ramps takes 0.6 s.
  EXPECT_NEAR(trace.steps * kDt, 0.6, 0.02);
}

TEST(Blender, NewTargetBlendsInWithoutAVelocityJump) {
  PoseBlender blender;
  Pose first;
  first.x = 0.05;
  blender.setTarget(first);
  for (int i = 0; i < 200; ++i) blender.step(kDt);  // moving at full speed
  const double v_before = blender.velocity().x;
  ASSERT_GT(v_before, 0.09);

  // Reverse: the new target is behind us. Velocity changes smoothly.
  Pose back;
  back.x = -0.02;
  blender.setTarget(back);
  blender.step(kDt);
  EXPECT_NEAR(blender.velocity().x, v_before - 1.0 * kDt, 1e-9);

  const Trace trace = run(blender, 10000);
  ASSERT_TRUE(blender.atTarget());
  EXPECT_DOUBLE_EQ(blender.setpoint().x, -0.02);
  EXPECT_LE(trace.max_accel, 1.0 * (1.0 + 1e-9));
}

TEST(Blender, StopHoldsTheCurrentSetpoint) {
  PoseBlender blender;
  Pose target;
  target.roll = deg2rad(5.0);
  blender.setTarget(target);
  for (int i = 0; i < 50; ++i) blender.step(kDt);
  const double held = blender.setpoint().roll;
  blender.stop();
  EXPECT_TRUE(blender.atTarget());
  for (int i = 0; i < 10; ++i) EXPECT_DOUBLE_EQ(blender.step(kDt).roll, held);
}

TEST(Blender, AxesMoveIndependently) {
  PoseBlender blender;
  Pose target;
  target.z = -0.01;
  target.yaw = deg2rad(3.0);
  blender.setTarget(target);
  run(blender, 10000);
  ASSERT_TRUE(blender.atTarget());
  EXPECT_DOUBLE_EQ(blender.setpoint().z, -0.01);
  EXPECT_DOUBLE_EQ(blender.setpoint().yaw, deg2rad(3.0));
  EXPECT_DOUBLE_EQ(blender.setpoint().x, 0.0);
}
