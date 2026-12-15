#include "stewart/geometry.hpp"

#include <cmath>

namespace stewart {

PlatformGeometry makeSymmetricGeometry(const SymmetricLayout& layout) {
  PlatformGeometry g;
  const double beta = deg2rad(layout.base_half_spread_deg);
  const double gamma = deg2rad(layout.platform_half_spread_deg);
  for (std::size_t k = 0; k < 3; ++k) {
    const double centre = deg2rad(120.0 * static_cast<double>(k));
    // Leg 2k: base anchor just before the pair centre, joined to the platform
    // anchor of the pair centred 60 degrees earlier.
    // Leg 2k+1: base anchor just after the pair centre, joined to the platform
    // anchor of the pair centred 60 degrees later.
    const double base_angles[2] = {centre - beta, centre + beta};
    const double platform_angles[2] = {centre - deg2rad(60.0) + gamma,
                                       centre + deg2rad(60.0) - gamma};
    for (std::size_t j = 0; j < 2; ++j) {
      const std::size_t leg = 2 * k + j;
      g.base_anchors[leg] = {layout.base_radius * std::cos(base_angles[j]),
                             layout.base_radius * std::sin(base_angles[j]), 0.0};
      g.platform_anchors[leg] = {layout.platform_radius * std::cos(platform_angles[j]),
                                 layout.platform_radius * std::sin(platform_angles[j]), 0.0};
    }
  }
  g.home_height = layout.home_height;
  g.min_leg_length = layout.min_leg_length;
  g.max_leg_length = layout.max_leg_length;
  return g;
}

PlatformGeometry defaultGeometry() { return makeSymmetricGeometry(SymmetricLayout{}); }

}  // namespace stewart
