// Inverse and forward kinematics of the Stewart platform.
#pragma once

#include <array>
#include <optional>

#include "stewart/geometry.hpp"
#include "stewart/pose.hpp"

namespace stewart {

using LegLengths = std::array<double, kLegCount>;

// Platform anchor points expressed in the base frame, for a given pose:
//   p_i = t + R * a_i,  with t = (x, y, home_height + z).
std::array<Vec3, kLegCount> platformAnchorsInBase(const PlatformGeometry& geometry,
                                                  const Pose& pose);

// Inverse kinematics: the six leg lengths L_i = |p_i - b_i| for a pose.
// This is closed form and always succeeds; whether the result is reachable
// is a separate question (see reachability.hpp).
LegLengths inverseKinematics(const PlatformGeometry& geometry, const Pose& pose);

struct ForwardKinematicsOptions {
  int max_iterations{30};
  double tolerance{1e-10};  // m, on the largest leg-length error
};

// Forward kinematics: the pose that produces the given leg lengths.
// There is no closed form, so this runs Newton-Raphson on the inverse
// kinematics, starting from `guess` (pass the last known pose for a fast,
// unambiguous answer). Returns nothing if it does not converge.
std::optional<Pose> forwardKinematics(const PlatformGeometry& geometry, const LegLengths& legs,
                                      const Pose& guess = Pose{},
                                      const ForwardKinematicsOptions& options = {});

}  // namespace stewart
