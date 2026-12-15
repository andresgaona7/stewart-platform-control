// Preset motions stay inside the limits, and a preset that would not is
// rejected before it starts.
#include <gtest/gtest.h>

#include <cmath>

#include "stewart/presets.hpp"

using namespace stewart;

namespace {

const PlatformGeometry kGeometry = defaultGeometry();
const WorkspaceLimits kLimits = WorkspaceLimits::defaults();
const MotionLimits kMotion = MotionLimits::defaults();

}  // namespace

TEST(Presets, ExamplePresetsStayInsideEveryLimit) {
  const PresetMotion presets[] = {
      rollVibration(deg2rad(5.0), 1.0, 6.0),
      pitchVibration(deg2rad(5.0), 1.0, 6.0),
      combinedRollPitch(deg2rad(4.0), deg2rad(4.0), 0.8, 6.0),
  };
  for (const PresetMotion& preset : presets) {
    const PresetCheck check = validatePreset(preset, Pose{}, kGeometry, kLimits, kMotion);
    EXPECT_TRUE(check.ok) << preset.name << ": " << check.message;

    // And independently: every leg inside the stroke at every millisecond.
    for (double t = 0.0; t <= preset.duration; t += 0.001) {
      for (double leg : inverseKinematics(kGeometry, samplePreset(preset, Pose{}, t))) {
        ASSERT_GE(leg, kGeometry.min_leg_length);
        ASSERT_LE(leg, kGeometry.max_leg_length);
      }
    }
  }
}

TEST(Presets, StartAndEndAtTheCentre) {
  Pose centre;
  centre.z = 0.01;
  const PresetMotion preset = combinedRollPitch(deg2rad(4.0), deg2rad(4.0), 0.8, 5.0);
  for (double t : {0.0, preset.duration}) {
    const Pose p = samplePreset(preset, centre, t);
    EXPECT_NEAR(p.roll, 0.0, 1e-12);
    EXPECT_NEAR(p.pitch, 0.0, 1e-12);
    EXPECT_DOUBLE_EQ(p.z, 0.01);
  }
}

TEST(Presets, ReachTheirAmplitudeAfterTheRamp) {
  const PresetMotion preset = rollVibration(deg2rad(5.0), 1.0, 6.0, 1.0);
  // sin peaks at t = 1.25 s (a quarter period after t = 1 s).
  EXPECT_NEAR(samplePreset(preset, Pose{}, 1.25).roll, deg2rad(5.0), 1e-12);
  EXPECT_DOUBLE_EQ(samplePreset(preset, Pose{}, 1.25).pitch, 0.0);
}

TEST(Presets, TooLargeAmplitudeIsRejected) {
  const PresetMotion preset = rollVibration(deg2rad(15.0), 0.2, 10.0);  // envelope is 12 deg
  const PresetCheck check = validatePreset(preset, Pose{}, kGeometry, kLimits, kMotion);
  EXPECT_FALSE(check.ok);
  EXPECT_NE(check.message.find("roll"), std::string::npos);
  EXPECT_GT(check.time, 0.5);  // fine early in the ramp, fails once it grows
}

TEST(Presets, TooFastIsRejected) {
  // 5 deg at 3 Hz needs about 94 deg/s and 1800 deg/s^2; the limits are
  // 40 deg/s and 400 deg/s^2.
  const PresetMotion preset = pitchVibration(deg2rad(5.0), 3.0, 4.0);
  const PresetCheck check = validatePreset(preset, Pose{}, kGeometry, kLimits, kMotion);
  EXPECT_FALSE(check.ok);
  EXPECT_NE(check.message.find("pitch"), std::string::npos);
}

TEST(Presets, CentreNearTheEdgeCanPushAPresetOut) {
  Pose centre;
  centre.roll = deg2rad(9.0);  // 9 + 5 deg > 12 deg envelope
  const PresetCheck check = validatePreset(rollVibration(deg2rad(5.0), 1.0, 6.0), centre,
                                           kGeometry, kLimits, kMotion);
  EXPECT_FALSE(check.ok);
}
