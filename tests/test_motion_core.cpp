// The operator-side logic with the simulated controller, step by step.
#include <gtest/gtest.h>

#include <cmath>

#include "stewart/motion_core.hpp"
#include "stewart/simulated_controller.hpp"

using namespace stewart;

namespace {

constexpr double kDt = 0.001;

struct Rig {
  PlatformGeometry geometry = defaultGeometry();
  WorkspaceLimits limits = WorkspaceLimits::defaults();
  SimulatedPlatformController controller{geometry, limits};
  MotionCore core{controller, geometry, limits};

  void runUntilIdle(int max_steps = 20000) {
    for (int i = 0; i < max_steps; ++i) {
      core.step(kDt);
      if (core.readout().mode != MotionMode::MovingToTarget &&
          core.readout().mode != MotionMode::RunningPreset) {
        return;
      }
    }
    FAIL() << "did not finish";
  }
};

Pose tilt(double roll_deg, double pitch_deg) {
  Pose p;
  p.roll = deg2rad(roll_deg);
  p.pitch = deg2rad(pitch_deg);
  return p;
}

}  // namespace

TEST(MotionCore, RefusesToMoveWithServosOff) {
  Rig rig;
  const Status s = rig.core.moveTo(tilt(2, 0));
  EXPECT_FALSE(s);
  EXPECT_NE(s.message().find("not enabled"), std::string::npos);
}

TEST(MotionCore, MovesToATargetAndTheReadoutAgrees) {
  Rig rig;
  ASSERT_TRUE(rig.core.enable());
  Pose target = tilt(3, -2);
  target.z = 0.02;
  ASSERT_TRUE(rig.core.moveTo(target));
  rig.runUntilIdle();
  for (int i = 0; i < 20; ++i) rig.core.step(kDt);  // let the actuators settle

  const Readout r = rig.core.readout();
  EXPECT_EQ(r.mode, MotionMode::Idle);
  EXPECT_TRUE(r.message.empty());
  const auto want = target.toArray();
  const auto got = r.measured.toArray();
  for (std::size_t a = 0; a < kAxisCount; ++a) EXPECT_NEAR(got[a], want[a], 1e-6);
  const auto legs = inverseKinematics(rig.geometry, target);
  for (std::size_t i = 0; i < kLegCount; ++i) EXPECT_NEAR(r.legs[i], legs[i], 1e-6);
}

TEST(MotionCore, UnreachableTargetIsReportedNotAttempted) {
  Rig rig;
  ASSERT_TRUE(rig.core.enable());
  Pose too_high;
  too_high.z = 0.06;  // outside the +/-50 mm envelope
  const Status s = rig.core.moveTo(too_high);
  EXPECT_FALSE(s);
  EXPECT_NE(s.message().find("z"), std::string::npos);
  for (int i = 0; i < 100; ++i) rig.core.step(kDt);
  const Readout r = rig.core.readout();
  EXPECT_EQ(r.mode, MotionMode::Idle);
  EXPECT_NEAR(r.measured.z, 0.0, 1e-9);
  EXPECT_EQ(r.message, s.message());
}

TEST(MotionCore, NewTargetDuringAMoveBlendsIn) {
  Rig rig;
  ASSERT_TRUE(rig.core.enable());
  ASSERT_TRUE(rig.core.moveTo(tilt(8, 0)));
  for (int i = 0; i < 100; ++i) rig.core.step(kDt);
  double before = rig.core.readout().commanded.roll;
  rig.core.step(kDt);
  double previous = rig.core.readout().commanded.roll;
  double previous_step = previous - before;
  ASSERT_GT(previous_step, 0.0);  // moving toward +8 deg
  ASSERT_TRUE(rig.core.moveTo(tilt(-4, 0)));  // change of mind part way
  for (int i = 0; i < 5000 && rig.core.readout().mode == MotionMode::MovingToTarget; ++i) {
    rig.core.step(kDt);
    const double now = rig.core.readout().commanded.roll;
    // The change per cycle never jumps by more than the acceleration allows.
    EXPECT_LE(std::abs((now - previous) - previous_step), deg2rad(400.0) * kDt * kDt + 1e-12);
    previous_step = now - previous;
    previous = now;
  }
  EXPECT_NEAR(rig.core.readout().commanded.roll, deg2rad(-4.0), 1e-12);
  EXPECT_EQ(rig.controller.state(), ControllerState::Enabled);
}

TEST(MotionCore, PresetRunsAndReturnsToItsCentre) {
  Rig rig;
  ASSERT_TRUE(rig.core.enable());
  ASSERT_TRUE(rig.core.startPreset(rollVibration(deg2rad(5.0), 1.0, 3.0)));
  EXPECT_EQ(rig.core.readout().preset, "roll vibration");
  double peak = 0.0;
  for (int i = 0; i < 4000 && rig.core.readout().mode == MotionMode::RunningPreset; ++i) {
    rig.core.step(kDt);
    peak = std::max(peak, rig.core.readout().commanded.roll);
  }
  EXPECT_EQ(rig.core.readout().mode, MotionMode::Idle);
  EXPECT_NEAR(peak, deg2rad(5.0), deg2rad(0.01));
  EXPECT_NEAR(rig.core.readout().commanded.roll, 0.0, 1e-12);
  EXPECT_EQ(rig.controller.state(), ControllerState::Enabled);
}

TEST(MotionCore, PresetThatWouldLeaveTheLimitsDoesNotStart) {
  Rig rig;
  ASSERT_TRUE(rig.core.enable());
  const Status s = rig.core.startPreset(rollVibration(deg2rad(15.0), 0.2, 10.0));
  EXPECT_FALSE(s);
  EXPECT_NE(s.message().find("preset rejected"), std::string::npos);
  EXPECT_EQ(rig.core.readout().mode, MotionMode::Idle);
}

TEST(MotionCore, AbortStopsAtOnce) {
  Rig rig;
  ASSERT_TRUE(rig.core.enable());
  ASSERT_TRUE(rig.core.startPreset(pitchVibration(deg2rad(5.0), 1.0, 5.0)));
  for (int i = 0; i < 1500; ++i) rig.core.step(kDt);
  rig.core.abort();
  const double held = rig.core.readout().commanded.pitch;
  EXPECT_NE(held, 0.0);
  for (int i = 0; i < 100; ++i) rig.core.step(kDt);
  EXPECT_EQ(rig.core.readout().mode, MotionMode::Idle);
  EXPECT_DOUBLE_EQ(rig.core.readout().commanded.pitch, held);
  EXPECT_TRUE(rig.core.readout().preset.empty());
}

TEST(MotionCore, ControllerFaultStopsMotionAndIsReported) {
  Rig rig;
  ASSERT_TRUE(rig.core.enable());
  ASSERT_TRUE(rig.core.moveTo(tilt(0, 6)));
  for (int i = 0; i < 50; ++i) rig.core.step(kDt);
  rig.controller.injectFault("drive 3 over temperature");
  rig.core.step(kDt);

  Readout r = rig.core.readout();
  EXPECT_EQ(r.mode, MotionMode::Faulted);
  EXPECT_EQ(r.controller, ControllerState::Fault);
  EXPECT_NE(r.message.find("over temperature"), std::string::npos);
  EXPECT_FALSE(rig.core.moveTo(Pose{}));
  EXPECT_FALSE(rig.core.enable());

  // Recover: reset, enable, and the platform can be sent home.
  ASSERT_TRUE(rig.core.resetFault());
  ASSERT_TRUE(rig.core.enable());
  ASSERT_TRUE(rig.core.home());
  rig.runUntilIdle();
  EXPECT_NEAR(rig.core.readout().commanded.pitch, 0.0, 1e-12);
}

TEST(MotionCore, ControllerRefusesAJumpThatSkipsTheBlender) {
  // Defence in depth: the simulated drives fault on a following error if a
  // setpoint jumps further than they can follow in one cycle.
  Rig rig;
  ASSERT_TRUE(rig.controller.enable());
  Pose jump;
  jump.z = 0.04;
  ASSERT_TRUE(rig.controller.moveTo(jump));
  rig.controller.cycle(kDt);
  EXPECT_EQ(rig.controller.state(), ControllerState::Fault);
  EXPECT_NE(rig.controller.lastError().find("following error"), std::string::npos);
}
