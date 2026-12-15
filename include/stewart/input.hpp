// Live control: map joystick axes and held keys to a limited range of motion.
#pragma once

#include <array>
#include <vector>

#include "stewart/pose.hpp"

namespace stewart {

// One joystick axis driving one degree of freedom. Full deflection (+/-1)
// maps to +/-range; the platform never goes further than that, however hard
// the stick is pushed.
struct AxisBinding {
  std::size_t joystick_axis{0};  // index into the axis values
  Axis target{Axis::Roll};
  double range{0.0};             // m or rad at full deflection
  double deadband{0.05};         // fraction of travel treated as centred
  bool invert{false};
};

class JoystickMapper {
 public:
  explicit JoystickMapper(std::vector<AxisBinding> bindings);

  // Joystick axis values (nominally -1..1) to a pose: centre + offsets.
  // Missing axes read as centred; values beyond +/-1 are clamped.
  Pose map(const std::vector<double>& axes, const Pose& centre = Pose{}) const;

  // A typical layout: left stick x/y -> roll/pitch (+/-5 deg),
  // right stick y -> heave (+/-20 mm), right stick x -> yaw (+/-5 deg).
  static JoystickMapper defaultMapping();

 private:
  std::vector<AxisBinding> bindings_;
};

enum class JogKey {
  XPlus, XMinus, YPlus, YMinus, ZPlus, ZMinus,
  RollPlus, RollMinus, PitchPlus, PitchMinus, YawPlus, YawMinus
};

// Held keys move the platform at a fixed rate per axis, up to a limit per
// axis. Opposite keys held together cancel.
class KeyboardJog {
 public:
  KeyboardJog(std::array<double, kAxisCount> rate, std::array<double, kAxisCount> range);

  // Advance by dt seconds with these keys held; returns the new offset.
  Pose update(const std::vector<JogKey>& held, double dt);
  const Pose& offset() const { return offset_; }
  void reset() { offset_ = Pose{}; }

  // 20 mm/s up to +/-30 mm; 5 deg/s up to +/-8 deg.
  static KeyboardJog defaultJog();

 private:
  std::array<double, kAxisCount> rate_;
  std::array<double, kAxisCount> range_;
  Pose offset_;
};

}  // namespace stewart
