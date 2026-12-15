#include "stewart/input.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace stewart {

JoystickMapper::JoystickMapper(std::vector<AxisBinding> bindings)
    : bindings_(std::move(bindings)) {}

Pose JoystickMapper::map(const std::vector<double>& axes, const Pose& centre) const {
  Pose pose = centre;
  for (const AxisBinding& b : bindings_) {
    double v = b.joystick_axis < axes.size() ? axes[b.joystick_axis] : 0.0;
    if (!std::isfinite(v)) v = 0.0;
    v = std::clamp(v, -1.0, 1.0);
    if (b.invert) v = -v;
    // Deadband, then rescale so the output still reaches full range.
    const double magnitude = std::abs(v);
    double scaled = 0.0;
    if (magnitude > b.deadband && b.deadband < 1.0) {
      scaled = (magnitude - b.deadband) / (1.0 - b.deadband);
      if (v < 0.0) scaled = -scaled;
    }
    pose[b.target] += scaled * b.range;
  }
  return pose;
}

JoystickMapper JoystickMapper::defaultMapping() {
  return JoystickMapper({
      {0, Axis::Roll, deg2rad(5.0), 0.05, false},
      {1, Axis::Pitch, deg2rad(5.0), 0.05, true},
      {2, Axis::Yaw, deg2rad(5.0), 0.05, false},
      {3, Axis::Z, 0.020, 0.05, true},
  });
}

KeyboardJog::KeyboardJog(std::array<double, kAxisCount> rate,
                         std::array<double, kAxisCount> range)
    : rate_(rate), range_(range) {}

Pose KeyboardJog::update(const std::vector<JogKey>& held, double dt) {
  std::array<int, kAxisCount> direction{};
  for (JogKey key : held) {
    const auto index = static_cast<std::size_t>(key);
    direction[index / 2] += (index % 2 == 0) ? 1 : -1;
  }
  auto values = offset_.toArray();
  for (std::size_t a = 0; a < kAxisCount; ++a) {
    const double d = static_cast<double>(std::clamp(direction[a], -1, 1));
    values[a] = std::clamp(values[a] + d * rate_[a] * dt, -range_[a], range_[a]);
  }
  offset_ = Pose::fromArray(values);
  return offset_;
}

KeyboardJog KeyboardJog::defaultJog() {
  const double mm_rate = 0.020, mm_range = 0.030;
  const double deg_rate = deg2rad(5.0), deg_range = deg2rad(8.0);
  return KeyboardJog({mm_rate, mm_rate, mm_rate, deg_rate, deg_rate, deg_rate},
                     {mm_range, mm_range, mm_range, deg_range, deg_range, deg_range});
}

}  // namespace stewart
