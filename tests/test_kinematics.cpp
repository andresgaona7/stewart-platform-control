// Inverse kinematics against leg lengths worked out by hand, and forward
// kinematics as its inverse.
#include <gtest/gtest.h>

#include <cmath>

#include "stewart/geometry.hpp"
#include "stewart/kinematics.hpp"

using namespace stewart;

namespace {

constexpr double kTol = 1e-12;

// A minimal geometry where every number is easy to check by hand: every base
// anchor at radius 0.3 m, every platform anchor at radius 0.2 m, each leg
// "straight out" (platform anchor at the same angle as its base anchor).
PlatformGeometry radialGeometry(double height) {
  PlatformGeometry g;
  for (std::size_t i = 0; i < kLegCount; ++i) {
    const double a = deg2rad(60.0 * static_cast<double>(i));
    g.base_anchors[i] = {0.3 * std::cos(a), 0.3 * std::sin(a), 0.0};
    g.platform_anchors[i] = {0.2 * std::cos(a), 0.2 * std::sin(a), 0.0};
  }
  g.home_height = height;
  g.min_leg_length = 0.0;
  g.max_leg_length = 10.0;
  return g;
}

}  // namespace

TEST(Kinematics, RotationMatrixIsOrthonormal) {
  const Mat3 r = rotationMatrix(0.3, -0.2, 1.1);
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      double d = 0.0;
      for (std::size_t k = 0; k < 3; ++k) d += r[i][k] * r[j][k];
      EXPECT_NEAR(d, i == j ? 1.0 : 0.0, kTol);
    }
  }
}

TEST(Kinematics, HomeLegLengthMatchesHandCalculation) {
  // Base anchor (0.3, 0, 0), platform anchor (0.2, 0, 0.4):
  // L = sqrt(0.1^2 + 0.4^2) = sqrt(0.17).
  const auto legs = inverseKinematics(radialGeometry(0.4), Pose{});
  for (double leg : legs) EXPECT_NEAR(leg, std::sqrt(0.17), kTol);
}

TEST(Kinematics, PureHeaveChangesOnlyTheVerticalPart) {
  Pose up;
  up.z = 0.05;  // 0.4 -> 0.45 m: L = sqrt(0.1^2 + 0.45^2)
  const auto legs = inverseKinematics(radialGeometry(0.4), up);
  for (double leg : legs) EXPECT_NEAR(leg, std::sqrt(0.01 + 0.2025), kTol);
}

TEST(Kinematics, PureRollMatchesHandCalculation) {
  // Roll by phi about x: platform anchor (px, py, 0) moves to
  // (px, py cos(phi), py sin(phi)), then up by the home height.
  const double phi = deg2rad(5.0);
  const double h = 0.4;
  Pose roll;
  roll.roll = phi;
  const PlatformGeometry g = radialGeometry(h);
  const auto legs = inverseKinematics(g, roll);
  for (std::size_t i = 0; i < kLegCount; ++i) {
    const Vec3 b = g.base_anchors[i];
    const Vec3 a = g.platform_anchors[i];
    const double dx = a.x - b.x;
    const double dy = a.y * std::cos(phi) - b.y;
    const double dz = h + a.y * std::sin(phi);
    EXPECT_NEAR(legs[i], std::sqrt(dx * dx + dy * dy + dz * dz), kTol) << "leg " << i + 1;
  }
  // Legs on the +y side get longer, legs on the -y side shorter, legs on the
  // x axis (y = 0) do not change.
  EXPECT_GT(legs[1], std::sqrt(0.17));
  EXPECT_LT(legs[4], std::sqrt(0.17));
  EXPECT_NEAR(legs[0], std::sqrt(0.17), kTol);
  EXPECT_NEAR(legs[3], std::sqrt(0.17), kTol);
}

TEST(Kinematics, PureYawMatchesHandCalculation) {
  // Yaw by psi: a platform anchor at angle a moves to angle a + psi, so the
  // horizontal gap is the law of cosines with an angle of psi.
  const double psi = deg2rad(10.0);
  Pose yaw;
  yaw.yaw = psi;
  const auto legs = inverseKinematics(radialGeometry(0.4), yaw);
  const double horizontal2 = 0.09 + 0.04 - 2 * 0.3 * 0.2 * std::cos(psi);
  for (double leg : legs) EXPECT_NEAR(leg, std::sqrt(horizontal2 + 0.16), kTol);
}

TEST(Kinematics, DefaultGeometryHasSixEqualLegsAtHome) {
  // Base anchor at 0.25 m, -10 deg; platform anchor at 0.15 m, -50 deg;
  // 0.30 m apart vertically. Law of cosines with a 40 degree gap.
  const double horizontal2 = 0.25 * 0.25 + 0.15 * 0.15 - 2 * 0.25 * 0.15 * std::cos(deg2rad(40.0));
  const double expected = std::sqrt(horizontal2 + 0.09);
  const auto legs = inverseKinematics(defaultGeometry(), Pose{});
  for (double leg : legs) EXPECT_NEAR(leg, expected, kTol);
  EXPECT_NEAR(expected, 0.34285, 1e-5);
}

TEST(Kinematics, ForwardKinematicsInvertsInverseKinematics) {
  const PlatformGeometry g = defaultGeometry();
  const Pose poses[] = {
      Pose{},
      Pose{0.01, -0.02, 0.03, 0.0, 0.0, 0.0},
      Pose{0.0, 0.0, 0.0, deg2rad(5.0), deg2rad(-4.0), deg2rad(10.0)},
      Pose{-0.03, 0.02, -0.02, deg2rad(-6.0), deg2rad(3.0), deg2rad(-8.0)},
  };
  for (const Pose& expected : poses) {
    const auto legs = inverseKinematics(g, expected);
    const auto solved = forwardKinematics(g, legs);  // starts from home
    ASSERT_TRUE(solved.has_value());
    const auto a = solved->toArray();
    const auto b = expected.toArray();
    for (std::size_t k = 0; k < kAxisCount; ++k) EXPECT_NEAR(a[k], b[k], 1e-9);
  }
}
