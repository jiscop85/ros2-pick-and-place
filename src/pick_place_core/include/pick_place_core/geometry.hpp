// Small vector and pose types. Units: metres and radians.
#pragma once

#include <array>
#include <cmath>

namespace pick_place {

constexpr double kPi = 3.14159265358979323846;

struct Vec3 {
  double x{0}, y{0}, z{0};
  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
  double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  double norm() const { return std::sqrt(dot(*this)); }
};

struct Mat3 {
  std::array<double, 9> m{1, 0, 0, 0, 1, 0, 0, 0, 1};  // row by row
  double operator()(int r, int c) const { return m[3 * r + c]; }
  Vec3 operator*(const Vec3& v) const;
  Mat3 operator*(const Mat3& o) const;
  Mat3 transpose() const;
  Vec3 column(int c) const { return {m[c], m[3 + c], m[6 + c]}; }
};

Mat3 rot_x(double a);
Mat3 rot_y(double a);
Mat3 rot_z(double a);
/// Angle of the rotation that turns a into b.
double angle_between(const Mat3& a, const Mat3& b);
/// Same angle in (-pi, pi].
double wrap(double a);

struct Pose {
  Vec3 p;
  Mat3 r;
  Pose operator*(const Pose& o) const { return {r * o.p + p, r * o.r}; }
};

/// Tool pointing straight down at a point, turned by yaw about the vertical.
Pose pointing_down(const Vec3& p, double yaw);

/// Box with any orientation; ``half`` are half the edge lengths.
struct Box {
  Pose pose;
  Vec3 half;
};

/// Line segment with a radius.
struct Capsule {
  Vec3 a, b;
  double radius{0};
};

double distance(const Vec3& p, const Box& box);
/// Gap between the surfaces; negative when they overlap (exact down to the capsule's axis touching the box).
double distance(const Capsule& c, const Box& box);
double distance(const Capsule& a, const Capsule& b);

}  // namespace pick_place
