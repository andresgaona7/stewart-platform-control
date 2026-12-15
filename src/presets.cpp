#include "stewart/presets.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace stewart {

namespace {

// Raised-cosine envelope: 0 at both ends, 1 in the middle, smooth in between.
double envelope(double t, double duration, double ramp) {
  if (ramp <= 0.0) return 1.0;
  const double r = std::min(ramp, duration / 2.0);
  if (t < r) return 0.5 * (1.0 - std::cos(kPi * t / r));
  if (t > duration - r) return 0.5 * (1.0 - std::cos(kPi * (duration - t) / r));
  return 1.0;
}

PresetMotion tilt(std::string name, double roll_amp, double pitch_amp, double pitch_phase,
                  double frequency_hz, double duration_s, double ramp_s) {
  const double w = 2.0 * kPi * frequency_hz;
  PresetMotion preset;
  preset.name = std::move(name);
  preset.duration = duration_s;
  preset.offset = [=](double t) {
    const double e = envelope(t, duration_s, ramp_s);
    Pose offset;
    offset.roll = e * roll_amp * std::sin(w * t);
    offset.pitch = e * pitch_amp * std::sin(w * t + pitch_phase);
    return offset;
  };
  return preset;
}

}  // namespace

PresetMotion rollVibration(double amplitude_rad, double frequency_hz, double duration_s,
                           double ramp_s) {
  return tilt("roll vibration", amplitude_rad, 0.0, 0.0, frequency_hz, duration_s, ramp_s);
}

PresetMotion pitchVibration(double amplitude_rad, double frequency_hz, double duration_s,
                            double ramp_s) {
  return tilt("pitch vibration", 0.0, amplitude_rad, 0.0, frequency_hz, duration_s, ramp_s);
}

PresetMotion combinedRollPitch(double roll_amplitude_rad, double pitch_amplitude_rad,
                               double frequency_hz, double duration_s, double ramp_s) {
  return tilt("combined roll and pitch", roll_amplitude_rad, pitch_amplitude_rad, kPi / 2.0,
              frequency_hz, duration_s, ramp_s);
}

Pose samplePreset(const PresetMotion& preset, const Pose& centre, double t) {
  return centre + preset.offset(std::clamp(t, 0.0, preset.duration));
}

PresetCheck validatePreset(const PresetMotion& preset, const Pose& centre,
                           const PlatformGeometry& geometry, const WorkspaceLimits& limits,
                           const MotionLimits& motion_limits, double sample_dt) {
  PresetCheck check;
  if (!preset.offset || !(preset.duration > 0.0) || !(sample_dt > 0.0)) {
    check.ok = false;
    check.message = "preset is empty";
    return check;
  }

  const auto steps = static_cast<long>(std::ceil(preset.duration / sample_dt));
  std::array<double, kAxisCount> previous{}, previous_velocity{};
  for (long k = 0; k <= steps; ++k) {
    const double t = std::min(static_cast<double>(k) * sample_dt, preset.duration);
    const Pose pose = samplePreset(preset, centre, t);

    const ReachResult reach = checkReachability(geometry, limits, pose);
    if (!reach.ok()) {
      check.ok = false;
      check.time = t;
      check.message = reach.message();
      return check;
    }

    const auto now = pose.toArray();
    for (std::size_t a = 0; a < kAxisCount && k > 0; ++a) {
      const double velocity = (now[a] - previous[a]) / sample_dt;
      const double acceleration = (velocity - previous_velocity[a]) / sample_dt;
      const char* problem = nullptr;
      if (std::abs(velocity) > motion_limits.max_velocity[a] * 1.0001) {
        problem = "velocity";
      } else if (k > 1 && std::abs(acceleration) > motion_limits.max_acceleration[a] * 1.0001) {
        problem = "acceleration";
      }
      if (problem != nullptr) {
        char buf[120];
        std::snprintf(buf, sizeof buf, "%s %s exceeds the motion limit", axisName(static_cast<Axis>(a)),
                      problem);
        check.ok = false;
        check.time = t;
        check.message = buf;
        return check;
      }
      previous_velocity[a] = velocity;
    }
    previous = now;
  }
  return check;
}

}  // namespace stewart
