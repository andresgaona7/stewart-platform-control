// Poses the platform cannot reach are rejected with a clear reason.
#include <gtest/gtest.h>

#include <limits>

#include "stewart/reachability.hpp"

using namespace stewart;

namespace {

// Wide workspace limits, so that the leg stroke is what decides.
const WorkspaceLimits kWide = WorkspaceLimits::symmetric(1.0, 1.0, deg2rad(60.0), deg2rad(60.0));

}  // namespace

TEST(Reachability, HomeIsReachable) {
  const auto r = checkReachability(defaultGeometry(), WorkspaceLimits::defaults(), Pose{});
  EXPECT_TRUE(r.ok());
  EXPECT_EQ(r.message(), "reachable");
}

TEST(Reachability, TooHighIsRejectedByLegTooLong) {
  Pose high;
  high.z = 0.08;  // legs would be about 415 mm, stroke ends at 400 mm
  const auto r = checkReachability(defaultGeometry(), kWide, high);
  EXPECT_EQ(r.reason, RejectReason::LegTooLong);
  EXPECT_GT(r.value, 0.400);
  EXPECT_DOUBLE_EQ(r.limit, 0.400);
  EXPECT_NE(r.message().find("too long"), std::string::npos);
  EXPECT_NE(r.message().find("400.0 mm"), std::string::npos);
}

TEST(Reachability, TooLowIsRejectedByLegTooShort) {
  Pose low;
  low.z = -0.08;  // legs would be about 276 mm, stroke starts at 280 mm
  const auto r = checkReachability(defaultGeometry(), kWide, low);
  EXPECT_EQ(r.reason, RejectReason::LegTooShort);
  EXPECT_NE(r.message().find("too short"), std::string::npos);
}

TEST(Reachability, ReportsTheLegThatFails) {
  // Raised and rolled hard: the legs on one side run out of stroke first.
  Pose tilted;
  tilted.z = 0.03;
  tilted.roll = deg2rad(20.0);
  const auto r = checkReachability(defaultGeometry(), kWide, tilted);
  ASSERT_FALSE(r.ok());
  const auto legs = inverseKinematics(defaultGeometry(), tilted);
  EXPECT_DOUBLE_EQ(r.value, legs[r.index]);
  // It is the first leg out of stroke, and the ones before it are fine.
  for (std::size_t i = 0; i < r.index; ++i) {
    EXPECT_GE(legs[i], 0.280);
    EXPECT_LE(legs[i], 0.400);
  }
}

TEST(Reachability, WorkspaceEnvelopeIsCheckedBeforeTheLegs) {
  Pose tilted;
  tilted.pitch = deg2rad(13.0);  // the legs could do it; the envelope is 12 deg
  const auto r = checkReachability(defaultGeometry(), WorkspaceLimits::defaults(), tilted);
  EXPECT_EQ(r.reason, RejectReason::OutsideWorkspace);
  EXPECT_EQ(r.index, static_cast<std::size_t>(Axis::Pitch));
  EXPECT_NEAR(r.limit, deg2rad(12.0), 1e-12);
  EXPECT_NE(r.message().find("pitch"), std::string::npos);
  EXPECT_TRUE(checkReachability(defaultGeometry(), kWide, tilted).ok());
}

TEST(Reachability, NotANumberIsRejected) {
  Pose bad;
  bad.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(checkReachability(defaultGeometry(), kWide, bad).reason, RejectReason::NotFinite);
}
