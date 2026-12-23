#include "pick_place_core/arm.hpp"

#include <algorithm>

namespace pick_place {

Pose Arm::forward(const Joints& q) const {
  const Mat3 r1 = rot_z(q[0]) * rot_y(q[1]), r2 = r1 * rot_y(q[2]);
  const Mat3 r = r2 * rot_z(q[3]) * rot_y(q[4]) * rot_z(q[5]);
  const Vec3 up{0, 0, 1};
  return {Vec3{0, 0, shoulder_height} + r1 * up * upper_arm + r2 * up * forearm + r * up * tool, r};
}

std::vector<Joints> Arm::inverse(const Pose& target) const {
  std::vector<Joints> out;
  const Vec3 wrist = target.p - target.r.column(2) * tool - Vec3{0, 0, shoulder_height};
  const double side = std::hypot(wrist.x, wrist.y), reach2 = wrist.dot(wrist);
  const double cos_elbow = (reach2 - upper_arm * upper_arm - forearm * forearm) / (2 * upper_arm * forearm);
  if (std::abs(cos_elbow) > 1) return out;
  const double heading = side > 1e-9 ? std::atan2(wrist.y, wrist.x) : 0.0;
  for (const double front : {1.0, -1.0}) {  // reach forwards, or turn the base round and reach over the back
    const double q1 = wrap(front > 0 ? heading : heading + kPi), r = front * side;
    for (const double elbow : {1.0, -1.0}) {
      const double q3 = elbow * std::acos(cos_elbow);
      const double q2 =
          wrap(std::atan2(r, wrist.z) - std::atan2(forearm * std::sin(q3), upper_arm + forearm * std::cos(q3)));
      const Mat3 w = (rot_z(q1) * rot_y(q2 + q3)).transpose() * target.r;  // z-y-z angles of the wrist
      const double bend = std::atan2(std::hypot(w(0, 2), w(1, 2)), w(2, 2));
      for (const double flip : {1.0, -1.0}) {
        Joints q{q1, q2, q3, 0, flip * bend, 0};
        if (std::sin(bend) > 1e-7) {
          q[3] = std::atan2(flip * w(1, 2), flip * w(0, 2));
          q[5] = std::atan2(flip * w(2, 1), -flip * w(2, 0));
        } else {  // straight or folded wrist: only the sum or difference of joints 4 and 6 matters
          q[5] = w(2, 2) > 0 ? std::atan2(w(1, 0), w(0, 0)) : std::atan2(w(1, 0), -w(0, 0));
        }
        if (within_limits(q)) out.push_back(q);
      }
    }
  }
  return out;
}

std::optional<Joints> Arm::inverse(const Pose& target, const Joints& near) const {
  const auto all = inverse(target);
  if (all.empty()) return std::nullopt;
  return *std::min_element(all.begin(), all.end(), [&](const Joints& a, const Joints& b) {
    return max_difference(a, near) < max_difference(b, near);
  });
}

bool Arm::within_limits(const Joints& q) const {
  for (int i = 0; i < kJoints; ++i)
    if (q[i] < lower[i] || q[i] > upper[i]) return false;
  return true;
}

std::array<Capsule, 4> Arm::shape(const Joints& q) const {
  const Mat3 r1 = rot_z(q[0]) * rot_y(q[1]), r2 = r1 * rot_y(q[2]);
  const Vec3 up{0, 0, 1}, shoulder{0, 0, shoulder_height};
  const Vec3 elbow = shoulder + r1 * up * upper_arm, wrist = elbow + r2 * up * forearm;
  const Vec3 hand = (r2 * rot_z(q[3]) * rot_y(q[4])) * up;
  return {Capsule{{0, 0, 0.07}, shoulder, 0.07}, Capsule{shoulder, elbow, 0.055}, Capsule{elbow, wrist, 0.045},
          Capsule{wrist, wrist + hand * (tool - 0.055), 0.04}};
}

double max_difference(const Joints& a, const Joints& b) {
  double d = 0;
  for (int i = 0; i < kJoints; ++i) d = std::max(d, std::abs(a[i] - b[i]));
  return d;
}

Joints interpolate(const Joints& a, const Joints& b, double t) {
  Joints q;
  for (int i = 0; i < kJoints; ++i) q[i] = a[i] + (b[i] - a[i]) * t;
  return q;
}

}  // namespace pick_place
