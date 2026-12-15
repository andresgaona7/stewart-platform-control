#include "stewart/pose.hpp"

#include <cstdio>

namespace stewart {

Mat3 rotationMatrix(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll), sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  // Rz(yaw) * Ry(pitch) * Rx(roll), written out.
  return Mat3{{
      {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
      {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
      {-sp, cp * sr, cp * cr},
  }};
}

Vec3 operator*(const Mat3& m, Vec3 v) {
  return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
          m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
          m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
}

const char* axisName(Axis axis) {
  switch (axis) {
    case Axis::X: return "x";
    case Axis::Y: return "y";
    case Axis::Z: return "z";
    case Axis::Roll: return "roll";
    case Axis::Pitch: return "pitch";
    case Axis::Yaw: return "yaw";
  }
  return "?";
}

double& Pose::operator[](Axis axis) {
  switch (axis) {
    case Axis::X: return x;
    case Axis::Y: return y;
    case Axis::Z: return z;
    case Axis::Roll: return roll;
    case Axis::Pitch: return pitch;
    case Axis::Yaw: return yaw;
  }
  return x;
}

double Pose::operator[](Axis axis) const { return const_cast<Pose&>(*this)[axis]; }

std::array<double, kAxisCount> Pose::toArray() const { return {x, y, z, roll, pitch, yaw}; }

Pose Pose::fromArray(const std::array<double, kAxisCount>& v) {
  return Pose{v[0], v[1], v[2], v[3], v[4], v[5]};
}

Pose operator+(const Pose& a, const Pose& b) {
  return Pose{a.x + b.x,       a.y + b.y,         a.z + b.z,
              a.roll + b.roll, a.pitch + b.pitch, a.yaw + b.yaw};
}

bool isFinite(const Pose& pose) {
  for (double v : pose.toArray()) {
    if (!std::isfinite(v)) return false;
  }
  return true;
}

namespace {
// Show tiny values (and negative zero) as a plain 0 in the readout.
double tidy(double v, double resolution) { return std::abs(v) < resolution / 2 ? 0.0 : v; }
}  // namespace

std::string toString(const Pose& p) {
  char buf[160];
  std::snprintf(buf, sizeof buf,
                "x=%+6.1f y=%+6.1f z=%+6.1f mm  roll=%+6.2f pitch=%+6.2f yaw=%+6.2f deg",
                tidy(p.x * 1e3, 0.1), tidy(p.y * 1e3, 0.1), tidy(p.z * 1e3, 0.1),
                tidy(rad2deg(p.roll), 0.01), tidy(rad2deg(p.pitch), 0.01),
                tidy(rad2deg(p.yaw), 0.01));
  return buf;
}

}  // namespace stewart
