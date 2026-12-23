#include "pick_place_core/geometry.hpp"

#include <algorithm>

namespace pick_place {

Vec3 Mat3::operator*(const Vec3& v) const {
  return {m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z,
          m[6] * v.x + m[7] * v.y + m[8] * v.z};
}

Mat3 Mat3::operator*(const Mat3& o) const {
  Mat3 out;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      out.m[3 * r + c] = m[3 * r] * o.m[c] + m[3 * r + 1] * o.m[3 + c] + m[3 * r + 2] * o.m[6 + c];
  return out;
}

Mat3 Mat3::transpose() const { return {{m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]}}; }

Mat3 rot_x(double a) {
  const double c = std::cos(a), s = std::sin(a);
  return {{1, 0, 0, 0, c, -s, 0, s, c}};
}
Mat3 rot_y(double a) {
  const double c = std::cos(a), s = std::sin(a);
  return {{c, 0, s, 0, 1, 0, -s, 0, c}};
}
Mat3 rot_z(double a) {
  const double c = std::cos(a), s = std::sin(a);
  return {{c, -s, 0, s, c, 0, 0, 0, 1}};
}

double angle_between(const Mat3& a, const Mat3& b) {
  const Mat3 d = a.transpose() * b;
  const Vec3 axis{d(2, 1) - d(1, 2), d(0, 2) - d(2, 0), d(1, 0) - d(0, 1)};
  return std::atan2(axis.norm(), d(0, 0) + d(1, 1) + d(2, 2) - 1);
}

double wrap(double a) {
  a = std::remainder(a, 2 * kPi);
  return a <= -kPi ? a + 2 * kPi : a;
}

Pose pointing_down(const Vec3& p, double yaw) { return {p, rot_z(yaw) * rot_x(kPi)}; }

double distance(const Vec3& p, const Box& box) {
  const Vec3 q = box.pose.r.transpose() * (p - box.pose.p);
  return Vec3{std::max(std::abs(q.x) - box.half.x, 0.0), std::max(std::abs(q.y) - box.half.y, 0.0),
              std::max(std::abs(q.z) - box.half.z, 0.0)}
      .norm();
}

double distance(const Capsule& c, const Box& box) {
  // The distance to a convex body is a convex function along the segment, so golden-section search finds the minimum.
  constexpr double kGolden = 0.6180339887498949;
  const Vec3 d = c.b - c.a;
  auto f = [&](double t) { return distance(c.a + d * t, box); };
  double lo = 0, hi = 1, x1 = hi - kGolden * (hi - lo), x2 = lo + kGolden * (hi - lo), f1 = f(x1), f2 = f(x2);
  double best = std::min({f(0), f(1), f1, f2});
  for (int i = 0; i < 40 && best > 0; ++i) {
    if (f1 < f2) {
      hi = x2, x2 = x1, f2 = f1, x1 = hi - kGolden * (hi - lo), f1 = f(x1);
    } else {
      lo = x1, x1 = x2, f1 = f2, x2 = lo + kGolden * (hi - lo), f2 = f(x2);
    }
    best = std::min({best, f1, f2});
  }
  return best - c.radius;
}

double distance(const Capsule& p, const Capsule& q) {
  // Closest points of two segments (Ericson, Real-Time Collision Detection, 5.1.9).
  const Vec3 d1 = p.b - p.a, d2 = q.b - q.a, r = p.a - q.a;
  const double a = d1.dot(d1), e = d2.dot(d2), f = d2.dot(r), c = d1.dot(r), b = d1.dot(d2), den = a * e - b * b;
  constexpr double kTiny = 1e-12;
  double s = 0, t = 0;
  if (a > kTiny && e > kTiny) {
    s = den > kTiny ? std::clamp((b * f - c * e) / den, 0.0, 1.0) : 0.0;
    t = (b * s + f) / e;
    if (t < 0) {
      t = 0, s = std::clamp(-c / a, 0.0, 1.0);
    } else if (t > 1) {
      t = 1, s = std::clamp((b - c) / a, 0.0, 1.0);
    }
  } else if (a > kTiny) {
    s = std::clamp(-c / a, 0.0, 1.0);
  } else if (e > kTiny) {
    t = std::clamp(f / e, 0.0, 1.0);
  }
  return (p.a + d1 * s - q.a - d2 * t).norm() - p.radius - q.radius;
}

}  // namespace pick_place
