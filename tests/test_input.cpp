// Joystick and keyboard input map to a limited range of motion.
#include <gtest/gtest.h>

#include <limits>

#include "stewart/input.hpp"

using namespace stewart;

TEST(Joystick, FullDeflectionGivesExactlyTheRange) {
  const JoystickMapper mapper({{0, Axis::Roll, deg2rad(5.0), 0.1, false}});
  EXPECT_NEAR(mapper.map({1.0}).roll, deg2rad(5.0), 1e-12);
  EXPECT_NEAR(mapper.map({-1.0}).roll, -deg2rad(5.0), 1e-12);
}

TEST(Joystick, PushingHarderDoesNotGoFurther) {
  const JoystickMapper mapper({{0, Axis::Z, 0.02, 0.1, false}});
  EXPECT_NEAR(mapper.map({1.7}).z, 0.02, 1e-12);
  EXPECT_NEAR(mapper.map({std::numeric_limits<double>::quiet_NaN()}).z, 0.0, 1e-12);
}

TEST(Joystick, DeadbandIsZeroAndTheRestIsRescaled) {
  const JoystickMapper mapper({{0, Axis::Pitch, 1.0, 0.1, false}});
  EXPECT_DOUBLE_EQ(mapper.map({0.08}).pitch, 0.0);
  EXPECT_DOUBLE_EQ(mapper.map({-0.1}).pitch, 0.0);
  EXPECT_NEAR(mapper.map({0.55}).pitch, 0.5, 1e-12);  // half way through the live travel
}

TEST(Joystick, InvertAndCentreAndMissingAxes) {
  const JoystickMapper mapper({{0, Axis::Roll, 1.0, 0.0, true}, {5, Axis::Yaw, 1.0, 0.0, false}});
  Pose centre;
  centre.z = 0.01;
  const Pose p = mapper.map({0.5}, centre);
  EXPECT_DOUBLE_EQ(p.roll, -0.5);
  EXPECT_DOUBLE_EQ(p.yaw, 0.0);  // axis 5 is not there: centred
  EXPECT_DOUBLE_EQ(p.z, 0.01);
}

TEST(KeyboardJog, HeldKeyMovesAtTheRateUpToTheLimit) {
  KeyboardJog jog = KeyboardJog::defaultJog();  // 20 mm/s, +/-30 mm
  for (int i = 0; i < 1000; ++i) jog.update({JogKey::ZPlus}, 0.001);
  EXPECT_NEAR(jog.offset().z, 0.020, 1e-9);
  for (int i = 0; i < 5000; ++i) jog.update({JogKey::ZPlus}, 0.001);
  EXPECT_DOUBLE_EQ(jog.offset().z, 0.030);
}

TEST(KeyboardJog, OppositeKeysCancelAndReleasedKeysHold) {
  KeyboardJog jog = KeyboardJog::defaultJog();
  jog.update({JogKey::RollMinus}, 0.5);
  const double held = jog.offset().roll;
  EXPECT_NEAR(held, -deg2rad(2.5), 1e-12);
  jog.update({JogKey::RollPlus, JogKey::RollMinus}, 0.5);
  EXPECT_DOUBLE_EQ(jog.offset().roll, held);
  jog.update({}, 0.5);
  EXPECT_DOUBLE_EQ(jog.offset().roll, held);
  jog.reset();
  EXPECT_DOUBLE_EQ(jog.offset().roll, 0.0);
}
