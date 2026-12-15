// The motion thread runs the platform while the caller stays free.
#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include "stewart/motion_thread.hpp"
#include "stewart/simulated_controller.hpp"

using namespace stewart;
using namespace std::chrono_literals;

namespace {

template <typename Predicate>
bool waitFor(Predicate done, std::chrono::milliseconds timeout) {
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(2ms);
  }
  return done();
}

}  // namespace

TEST(MotionThread, MovesInTheBackgroundAndStopsCleanly) {
  const PlatformGeometry geometry = defaultGeometry();
  const WorkspaceLimits limits = WorkspaceLimits::defaults();
  SimulatedPlatformController controller(geometry, limits);
  MotionCore core(controller, geometry, limits);
  MotionThread thread(core, 1ms);
  thread.start();
  ASSERT_TRUE(thread.running());

  ASSERT_TRUE(thread.enable());
  Pose target;
  target.roll = deg2rad(3.0);
  ASSERT_TRUE(thread.moveTo(target));  // returns at once
  EXPECT_EQ(thread.readout().mode, MotionMode::MovingToTarget);

  // The motion takes about 0.2 s of motion-thread time; allow plenty of
  // wall time for a busy CI machine.
  ASSERT_TRUE(waitFor([&] { return thread.readout().mode == MotionMode::Idle; }, 5000ms));
  EXPECT_NEAR(thread.readout().commanded.roll, deg2rad(3.0), 1e-12);
  EXPECT_GT(thread.timing().cycles, 100u);

  // Abort during a preset.
  ASSERT_TRUE(thread.startPreset(rollVibration(deg2rad(2.0), 1.0, 10.0)));
  std::this_thread::sleep_for(50ms);
  thread.abort();
  EXPECT_EQ(thread.readout().mode, MotionMode::Idle);

  thread.stop();
  EXPECT_FALSE(thread.running());
  const auto cycles = thread.timing().cycles;
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(thread.timing().cycles, cycles);
}
