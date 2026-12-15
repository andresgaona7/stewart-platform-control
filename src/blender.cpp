#include "stewart/blender.hpp"

#include <algorithm>
#include <cmath>

namespace stewart {

MotionLimits MotionLimits::defaults() {
  MotionLimits m;
  m.max_velocity = {0.10, 0.10, 0.10, deg2rad(40.0), deg2rad(40.0), deg2rad(40.0)};
  m.max_acceleration = {1.0, 1.0, 1.0, deg2rad(400.0), deg2rad(400.0), deg2rad(400.0)};
  return m;
}

PoseBlender::PoseBlender(MotionLimits limits) : limits_(limits) {}

void PoseBlender::reset(const Pose& pose, const Pose& velocity) {
  position_ = pose;
  velocity_ = velocity;
  target_ = pose;
}

void PoseBlender::setTarget(const Pose& target) { target_ = target; }

void PoseBlender::stop() {
  target_ = position_;
  velocity_ = Pose{};
}

bool PoseBlender::atTarget() const {
  const auto p = position_.toArray();
  const auto t = target_.toArray();
  const auto v = velocity_.toArray();
  for (std::size_t a = 0; a < kAxisCount; ++a) {
    if (p[a] != t[a] || v[a] != 0.0) return false;
  }
  return true;
}

Pose PoseBlender::step(double dt) {
  auto p = position_.toArray();
  auto v = velocity_.toArray();
  const auto t = target_.toArray();

  for (std::size_t a = 0; a < kAxisCount; ++a) {
    const double vmax = limits_.max_velocity[a];
    const double amax = limits_.max_acceleration[a];
    const double dv_max = amax * dt;
    const double error = t[a] - p[a];
    if (error == 0.0 && v[a] == 0.0) continue;  // resting on target

    // The fastest speed from which we can still brake to a stop exactly at
    // the target, cycle by cycle: the braking distance from speed v is
    // v^2 / (2 a) + v dt / 2, so solve that for the remaining distance.
    const double distance = std::abs(error);
    const double braking_speed =
        amax * (-0.5 * dt + std::sqrt(0.25 * dt * dt + 2.0 * distance / amax));
    // Also never faster than the velocity limit, or than the speed that
    // covers the remaining distance in this one cycle.
    const double landing_speed = distance / dt;
    const double speed = std::min({vmax, braking_speed, landing_speed});
    const double desired = error >= 0.0 ? speed : -speed;

    // Change the velocity toward that speed, no faster than the acceleration
    // limit. This is what makes a new target blend into the current motion.
    const double v_before = v[a];
    v[a] += std::clamp(desired - v_before, -dv_max, dv_max);
    if (speed == landing_speed && std::abs(desired - v_before) <= dv_max) {
      p[a] = t[a];  // lands this cycle; set it exactly to avoid rounding short
    } else {
      p[a] += v[a] * dt;
    }
  }

  position_ = Pose::fromArray(p);
  velocity_ = Pose::fromArray(v);
  return position_;
}

}  // namespace stewart
