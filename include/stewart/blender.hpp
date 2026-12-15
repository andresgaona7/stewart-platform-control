// Blended motion: each new target flows into the motion already under way.
#pragma once

#include <array>

#include "stewart/pose.hpp"

namespace stewart {

struct MotionLimits {
  // Per axis, in the Axis order: m/s and m/s^2 for x, y, z; rad/s and
  // rad/s^2 for roll, pitch, yaw.
  std::array<double, kAxisCount> max_velocity{};
  std::array<double, kAxisCount> max_acceleration{};

  // The limits used by the examples: 100 mm/s and 1 m/s^2 in translation,
  // 40 deg/s and 400 deg/s^2 in rotation.
  static MotionLimits defaults();
};

// A per-axis setpoint generator with velocity and acceleration limits.
//
// Live commands from a keyboard or joystick arrive as a stream of small,
// uneven steps. Sending them straight to the platform would make it jerk.
// The blender keeps its own velocity: when a new target arrives it does not
// stop and restart, it bends the current motion toward the new target, and it
// brakes early enough to arrive without overshoot.
class PoseBlender {
 public:
  explicit PoseBlender(MotionLimits limits = MotionLimits::defaults());

  // Jump to a pose (and optionally a velocity) with no blending, for example
  // when the servos are enabled or when a preset hands over.
  void reset(const Pose& pose, const Pose& velocity = Pose{});

  // Replace the target. The motion toward the old target blends into the new one.
  void setTarget(const Pose& target);

  // Hold the current setpoint and drop the velocity to zero at once
  // (the "abort" button).
  void stop();

  // Advance by dt seconds and return the new setpoint.
  Pose step(double dt);

  const Pose& setpoint() const { return position_; }
  const Pose& velocity() const { return velocity_; }
  const Pose& target() const { return target_; }
  bool atTarget() const;
  const MotionLimits& limits() const { return limits_; }

 private:
  MotionLimits limits_;
  Pose position_;
  Pose velocity_;
  Pose target_;
};

}  // namespace stewart
