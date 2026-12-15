// Preset motions: roll vibration, pitch vibration, and combined roll and pitch.
#pragma once

#include <functional>
#include <string>

#include "stewart/blender.hpp"
#include "stewart/geometry.hpp"
#include "stewart/pose.hpp"
#include "stewart/reachability.hpp"

namespace stewart {

// A preset is an offset from a centre pose as a function of time. It starts
// and ends at zero offset, with a smooth ramp in and out, so it can start
// from wherever the platform is resting and hand back there when it ends.
struct PresetMotion {
  std::string name;
  double duration{0.0};                 // s
  std::function<Pose(double)> offset;   // t in [0, duration] -> offset from centre
};

// A sinusoidal tilt about x (roll) or y (pitch). The amplitude ramps up over
// ramp_s seconds with a raised-cosine envelope and back down at the end.
PresetMotion rollVibration(double amplitude_rad, double frequency_hz, double duration_s,
                           double ramp_s = 1.0);
PresetMotion pitchVibration(double amplitude_rad, double frequency_hz, double duration_s,
                            double ramp_s = 1.0);
// Roll and pitch together, a quarter period apart, so the platform wobbles
// around a circle rather than along a line.
PresetMotion combinedRollPitch(double roll_amplitude_rad, double pitch_amplitude_rad,
                               double frequency_hz, double duration_s, double ramp_s = 1.0);

// Pose of a preset at time t (clamped to [0, duration]) around a centre pose.
Pose samplePreset(const PresetMotion& preset, const Pose& centre, double t);

struct PresetCheck {
  bool ok{true};
  double time{0.0};      // when the first problem occurs, s
  std::string message;   // what the problem is
};

// Samples the whole preset every sample_dt seconds before it runs, and checks
// every sample: reachable (workspace and leg stroke), and within the velocity
// and acceleration limits so it can be played without lagging behind.
PresetCheck validatePreset(const PresetMotion& preset, const Pose& centre,
                           const PlatformGeometry& geometry, const WorkspaceLimits& limits,
                           const MotionLimits& motion_limits, double sample_dt = 0.001);

}  // namespace stewart
