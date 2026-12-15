// Geometry of a 6-6 Stewart platform: where the six legs attach.
#pragma once

#include <array>

#include "stewart/pose.hpp"

namespace stewart {

constexpr std::size_t kLegCount = 6;

struct PlatformGeometry {
  // Leg i runs from base_anchors[i] (base frame) to platform_anchors[i]
  // (platform frame). Both frames have z up; the base frame sits on the floor.
  std::array<Vec3, kLegCount> base_anchors{};
  std::array<Vec3, kLegCount> platform_anchors{};
  // Height of the platform frame origin above the base frame at home.
  double home_height{0.0};
  // Stroke of the actuators: allowed leg length, anchor to anchor, in metres.
  double min_leg_length{0.0};
  double max_leg_length{0.0};
};

// The usual "three pairs" layout. Base anchors come in pairs centred on
// 0, 120 and 240 degrees; platform anchors come in pairs centred on 60, 180
// and 300 degrees. Each leg joins a base anchor to the nearest platform
// anchor of the neighbouring pair, which gives the familiar zig-zag of legs.
struct SymmetricLayout {
  double base_radius{0.25};                // m
  double platform_radius{0.15};            // m
  double base_half_spread_deg{10.0};       // half the angle between a base pair
  double platform_half_spread_deg{10.0};   // half the angle between a platform pair
  double home_height{0.30};                // m
  double min_leg_length{0.28};             // m
  double max_leg_length{0.40};             // m
};

PlatformGeometry makeSymmetricGeometry(const SymmetricLayout& layout);

// The geometry used by the examples: a desk-sized platform with
// SymmetricLayout's defaults (about 343 mm legs at home, 280-400 mm stroke).
PlatformGeometry defaultGeometry();

}  // namespace stewart
