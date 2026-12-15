// The check that runs before every move: can the platform reach this pose?
#pragma once

#include <string>

#include "stewart/geometry.hpp"
#include "stewart/kinematics.hpp"
#include "stewart/pose.hpp"

namespace stewart {

// A software envelope on the pose itself, on top of the actuator stroke.
// It keeps the operator inside a range that was agreed for testing, even
// where the legs could go further.
struct WorkspaceLimits {
  Pose lower;
  Pose upper;

  // +/- limits per axis: translation in metres, tilt and yaw in radians.
  static WorkspaceLimits symmetric(double xy, double z, double tilt, double yaw);
  // The limits used by the examples: +/-60 mm in x and y, +/-50 mm in z,
  // +/-12 degrees of roll and pitch, +/-20 degrees of yaw.
  static WorkspaceLimits defaults();
};

enum class RejectReason { None, NotFinite, OutsideWorkspace, LegTooShort, LegTooLong };

struct ReachResult {
  RejectReason reason{RejectReason::None};
  // Which axis (OutsideWorkspace) or leg (LegTooShort / LegTooLong) failed.
  std::size_t index{0};
  double value{0.0};  // the offending value (m or rad)
  double limit{0.0};  // the limit it broke
  LegLengths legs{};  // the computed leg lengths (when they were computed)

  bool ok() const { return reason == RejectReason::None; }
  // A sentence for the operator, e.g. "leg 4 too long: 403.1 mm > 400.0 mm".
  std::string message() const;
};

// Checks, in order: finite numbers, the workspace envelope, then every leg
// against the actuator stroke. Returns the first problem found.
ReachResult checkReachability(const PlatformGeometry& geometry, const WorkspaceLimits& limits,
                              const Pose& pose);

}  // namespace stewart
