// Runs the three preset motions on the simulated platform, in simulated time,
// and writes a CSV log and SVG pictures for each one.
//
//   ./preset_demo [output_dir]      (default: preset_output)
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "stewart/motion_core.hpp"
#include "stewart/plot.hpp"
#include "stewart/simulated_controller.hpp"

using namespace stewart;

namespace {

constexpr double kDt = 0.001;  // 1 ms control cycle

std::string slug(std::string name) {
  std::replace(name.begin(), name.end(), ' ', '_');
  return name;
}

void runPreset(MotionCore& core, const PlatformGeometry& geometry, const PresetMotion& preset,
               const std::filesystem::path& dir) {
  std::printf("\n== %s (%.1f s)\n", preset.name.c_str(), preset.duration);
  const Status started = core.startPreset(preset);
  if (!started) {
    std::printf("   not started: %s\n", started.message().c_str());
    return;
  }

  std::vector<Sample> samples;
  double t = 0.0, peak_tilt = -1.0;
  Pose peak_pose;
  double shortest = 1e9, longest = 0.0;
  int cycle = 0;
  while (core.readout().mode == MotionMode::RunningPreset) {
    core.step(kDt);
    t += kDt;
    const Readout r = core.readout();
    for (double leg : r.legs) {
      shortest = std::min(shortest, leg);
      longest = std::max(longest, leg);
    }
    const double tilt = std::hypot(r.measured.roll, r.measured.pitch);
    if (tilt > peak_tilt) {
      peak_tilt = tilt;
      peak_pose = r.measured;
    }
    if (cycle++ % 5 == 0) samples.push_back({t, r.measured, r.legs});
  }

  const Readout end = core.readout();
  if (end.mode == MotionMode::Faulted) {
    std::printf("   stopped: %s\n", end.message.c_str());
    return;
  }
  std::printf("   peak tilt %.2f deg; legs %.1f to %.1f mm (stroke %.0f to %.0f mm)\n",
              rad2deg(peak_tilt), shortest * 1e3, longest * 1e3, geometry.min_leg_length * 1e3,
              geometry.max_leg_length * 1e3);
  std::printf("   margin to the stroke ends: %.1f mm\n",
              std::min(shortest - geometry.min_leg_length, geometry.max_leg_length - longest) * 1e3);

  const std::string base = (dir / slug(preset.name)).string();
  const bool ok = writeCsv(base + ".csv", samples) &&
                  writeLegLengthSvg(base + "_legs.svg", samples, geometry,
                                    preset.name + ": leg lengths") &&
                  writePlatformSvg(base + "_peak.svg", geometry, peak_pose,
                                   preset.name + ": at peak tilt");
  std::printf("   %s %s.csv, %s_legs.svg, %s_peak.svg\n", ok ? "wrote" : "FAILED to write",
              base.c_str(), base.c_str(), base.c_str());
}

}  // namespace

int main(int argc, char** argv) {
  const std::filesystem::path dir = argc > 1 ? argv[1] : "preset_output";
  std::filesystem::create_directories(dir);

  const PlatformGeometry geometry = defaultGeometry();
  const WorkspaceLimits limits = WorkspaceLimits::defaults();
  SimulatedPlatformController controller(geometry, limits);
  MotionCore core(controller, geometry, limits);

  if (Status s = core.enable(); !s) {
    std::printf("enable failed: %s\n", s.message().c_str());
    return 1;
  }
  std::printf("Simulated Stewart platform, legs %.1f mm at home\n",
              inverseKinematics(geometry, Pose{})[0] * 1e3);
  writePlatformSvg((dir / "home.svg").string(), geometry, Pose{}, "home pose");

  runPreset(core, geometry, rollVibration(deg2rad(5.0), 1.0, 6.0), dir);
  runPreset(core, geometry, pitchVibration(deg2rad(5.0), 1.0, 6.0), dir);
  runPreset(core, geometry, combinedRollPitch(deg2rad(4.0), deg2rad(4.0), 0.8, 6.0), dir);

  // Two presets the checks refuse before anything moves.
  runPreset(core, geometry, rollVibration(deg2rad(15.0), 0.2, 10.0), dir);
  runPreset(core, geometry, pitchVibration(deg2rad(5.0), 3.0, 4.0), dir);

  return core.readout().mode == MotionMode::Faulted ? 1 : 0;
}
