// Basic types: 3D vectors, rotations and the 6-DOF platform pose.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <string>

namespace stewart {

constexpr double kPi = 3.14159265358979323846;
constexpr double deg2rad(double deg) { return deg * kPi / 180.0; }
constexpr double rad2deg(double rad) { return rad * 180.0 / kPi; }

struct Vec3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(double s, Vec3 v) { return {s * v.x, s * v.y, s * v.z}; }
inline double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double norm(Vec3 v) { return std::sqrt(dot(v, v)); }

using Mat3 = std::array<std::array<double, 3>, 3>;

// Rotation from the platform frame to the base frame:
// R = Rz(yaw) * Ry(pitch) * Rx(roll)  (roll about x, then pitch about y,
// then yaw about z, all about the fixed base axes).
Mat3 rotationMatrix(double roll, double pitch, double yaw);
Vec3 operator*(const Mat3& m, Vec3 v);

// The six degrees of freedom, in the order used by every array in this
// library.
enum class Axis : std::size_t { X = 0, Y, Z, Roll, Pitch, Yaw };
constexpr std::size_t kAxisCount = 6;
const char* axisName(Axis axis);

// Pose of the moving platform, relative to its home pose.
// x, y, z in metres (z up); roll, pitch, yaw in radians.
// Pose{} is the home pose.
struct Pose {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};

  double& operator[](Axis axis);
  double operator[](Axis axis) const;
  std::array<double, kAxisCount> toArray() const;
  static Pose fromArray(const std::array<double, kAxisCount>& values);
};

Pose operator+(const Pose& a, const Pose& b);
bool isFinite(const Pose& pose);

// "x=+1.0 mm y=... roll=+2.00 deg ..." for logs and the readout.
std::string toString(const Pose& pose);

}  // namespace stewart
