#include "stewart/kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace stewart {

std::array<Vec3, kLegCount> platformAnchorsInBase(const PlatformGeometry& geometry,
                                                  const Pose& pose) {
  const Mat3 r = rotationMatrix(pose.roll, pose.pitch, pose.yaw);
  const Vec3 t{pose.x, pose.y, geometry.home_height + pose.z};
  std::array<Vec3, kLegCount> points{};
  for (std::size_t i = 0; i < kLegCount; ++i) {
    points[i] = t + r * geometry.platform_anchors[i];
  }
  return points;
}

LegLengths inverseKinematics(const PlatformGeometry& geometry, const Pose& pose) {
  const auto points = platformAnchorsInBase(geometry, pose);
  LegLengths legs{};
  for (std::size_t i = 0; i < kLegCount; ++i) {
    legs[i] = norm(points[i] - geometry.base_anchors[i]);
  }
  return legs;
}

namespace {

using Mat6 = std::array<std::array<double, 6>, 6>;
using Vec6 = std::array<double, 6>;

// Solves a * x = b by Gaussian elimination with partial pivoting.
// Returns false if the matrix is (numerically) singular.
bool solve6(Mat6 a, Vec6 b, Vec6& x) {
  for (std::size_t col = 0; col < 6; ++col) {
    std::size_t pivot = col;
    for (std::size_t row = col + 1; row < 6; ++row) {
      if (std::abs(a[row][col]) > std::abs(a[pivot][col])) pivot = row;
    }
    if (std::abs(a[pivot][col]) < 1e-12) return false;
    std::swap(a[col], a[pivot]);
    std::swap(b[col], b[pivot]);
    for (std::size_t row = col + 1; row < 6; ++row) {
      const double f = a[row][col] / a[col][col];
      for (std::size_t k = col; k < 6; ++k) a[row][k] -= f * a[col][k];
      b[row] -= f * b[col];
    }
  }
  for (std::size_t i = 6; i-- > 0;) {
    double sum = b[i];
    for (std::size_t k = i + 1; k < 6; ++k) sum -= a[i][k] * x[k];
    x[i] = sum / a[i][i];
  }
  return true;
}

}  // namespace

std::optional<Pose> forwardKinematics(const PlatformGeometry& geometry, const LegLengths& legs,
                                      const Pose& guess, const ForwardKinematicsOptions& options) {
  Vec6 q = guess.toArray();
  constexpr double kStep = 1e-7;  // finite-difference step for the Jacobian

  for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
    const LegLengths current = inverseKinematics(geometry, Pose::fromArray(q));
    Vec6 residual{};
    double worst = 0.0;
    for (std::size_t i = 0; i < kLegCount; ++i) {
      residual[i] = current[i] - legs[i];
      worst = std::max(worst, std::abs(residual[i]));
    }
    if (worst < options.tolerance) return Pose::fromArray(q);

    // Jacobian d(leg lengths)/d(pose), by central differences.
    Mat6 jacobian{};
    for (std::size_t j = 0; j < 6; ++j) {
      Vec6 plus = q, minus = q;
      plus[j] += kStep;
      minus[j] -= kStep;
      const LegLengths lp = inverseKinematics(geometry, Pose::fromArray(plus));
      const LegLengths lm = inverseKinematics(geometry, Pose::fromArray(minus));
      for (std::size_t i = 0; i < kLegCount; ++i) {
        jacobian[i][j] = (lp[i] - lm[i]) / (2.0 * kStep);
      }
    }

    Vec6 delta{};
    if (!solve6(jacobian, residual, delta)) return std::nullopt;  // singular pose
    for (std::size_t j = 0; j < 6; ++j) q[j] -= delta[j];
  }
  return std::nullopt;
}

}  // namespace stewart
