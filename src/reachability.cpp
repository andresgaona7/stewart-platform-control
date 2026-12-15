#include "stewart/reachability.hpp"

#include <cstdio>

namespace stewart {

WorkspaceLimits WorkspaceLimits::symmetric(double xy, double z, double tilt, double yaw) {
  WorkspaceLimits limits;
  limits.upper = Pose{xy, xy, z, tilt, tilt, yaw};
  limits.lower = Pose{-xy, -xy, -z, -tilt, -tilt, -yaw};
  return limits;
}

WorkspaceLimits WorkspaceLimits::defaults() {
  return symmetric(0.060, 0.050, deg2rad(12.0), deg2rad(20.0));
}

namespace {

bool isAngle(std::size_t axis) { return axis >= static_cast<std::size_t>(Axis::Roll); }

}  // namespace

std::string ReachResult::message() const {
  char buf[160];
  switch (reason) {
    case RejectReason::None:
      return "reachable";
    case RejectReason::NotFinite:
      return "pose contains a value that is not a number";
    case RejectReason::OutsideWorkspace: {
      const char* name = axisName(static_cast<Axis>(index));
      if (isAngle(index)) {
        std::snprintf(buf, sizeof buf, "%s %.2f deg is outside the allowed range (limit %.2f deg)",
                      name, rad2deg(value), rad2deg(limit));
      } else {
        std::snprintf(buf, sizeof buf, "%s %.1f mm is outside the allowed range (limit %.1f mm)",
                      name, value * 1e3, limit * 1e3);
      }
      return buf;
    }
    case RejectReason::LegTooShort:
      std::snprintf(buf, sizeof buf, "leg %zu too short: %.1f mm < %.1f mm", index + 1,
                    value * 1e3, limit * 1e3);
      return buf;
    case RejectReason::LegTooLong:
      std::snprintf(buf, sizeof buf, "leg %zu too long: %.1f mm > %.1f mm", index + 1,
                    value * 1e3, limit * 1e3);
      return buf;
  }
  return "unknown";
}

ReachResult checkReachability(const PlatformGeometry& geometry, const WorkspaceLimits& limits,
                              const Pose& pose) {
  ReachResult result;
  if (!isFinite(pose)) {
    result.reason = RejectReason::NotFinite;
    return result;
  }

  const auto values = pose.toArray();
  const auto lower = limits.lower.toArray();
  const auto upper = limits.upper.toArray();
  for (std::size_t axis = 0; axis < kAxisCount; ++axis) {
    if (values[axis] < lower[axis] || values[axis] > upper[axis]) {
      result.reason = RejectReason::OutsideWorkspace;
      result.index = axis;
      result.value = values[axis];
      result.limit = values[axis] < lower[axis] ? lower[axis] : upper[axis];
      return result;
    }
  }

  result.legs = inverseKinematics(geometry, pose);
  for (std::size_t leg = 0; leg < kLegCount; ++leg) {
    const double length = result.legs[leg];
    if (length < geometry.min_leg_length) {
      result.reason = RejectReason::LegTooShort;
      result.index = leg;
      result.value = length;
      result.limit = geometry.min_leg_length;
      return result;
    }
    if (length > geometry.max_leg_length) {
      result.reason = RejectReason::LegTooLong;
      result.index = leg;
      result.value = length;
      result.limit = geometry.max_leg_length;
      return result;
    }
  }
  return result;
}

}  // namespace stewart
