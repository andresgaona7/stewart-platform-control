// Plain-file output for the examples: CSV logs and simple SVG pictures.
// No plotting library needed; open the SVG files in any browser.
#pragma once

#include <string>
#include <vector>

#include "stewart/geometry.hpp"
#include "stewart/kinematics.hpp"
#include "stewart/pose.hpp"

namespace stewart {

struct Sample {
  double time{0.0};
  Pose pose;
  LegLengths legs{};
};

// time_s, x_mm, y_mm, z_mm, roll_deg, pitch_deg, yaw_deg, leg1_mm ... leg6_mm
bool writeCsv(const std::string& path, const std::vector<Sample>& samples);

// The six leg lengths over time, with the stroke limits drawn as dashed lines.
bool writeLegLengthSvg(const std::string& path, const std::vector<Sample>& samples,
                       const PlatformGeometry& geometry, const std::string& title);

// The platform at one pose: a top view (anchors and legs from above) and a
// side view (looking along y), with the base in grey and the top in blue.
bool writePlatformSvg(const std::string& path, const PlatformGeometry& geometry,
                      const Pose& pose, const std::string& title);

}  // namespace stewart
