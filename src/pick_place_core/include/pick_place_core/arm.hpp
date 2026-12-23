// Six-axis arm with a spherical wrist: forward kinematics, closed-form inverse kinematics, collision shape.
#pragma once

#include <array>
#include <optional>
#include <vector>

#include "pick_place_core/geometry.hpp"

namespace pick_place {

constexpr int kJoints = 6;
using Joints = std::array<double, kJoints>;

struct Arm {
  // With all joints at zero the arm points straight up. Axes: z y y z y z.
  double shoulder_height{0.33}, upper_arm{0.42}, forearm{0.40}, tool{0.18};
  Joints lower{-2.9, -2.0, -2.6, -2.9, -2.1, -3.1};
  Joints upper{2.9, 2.0, 2.6, 2.9, 2.1, 3.1};
  Joints max_velocity{2.0, 2.0, 2.5, 3.5, 3.5, 4.0};         // rad/s
  Joints max_acceleration{6.0, 6.0, 8.0, 12.0, 12.0, 15.0};  // rad/s^2

  /// Pose of the point between the finger tips.
  Pose forward(const Joints& q) const;
  /// All solutions within the joint limits, at most eight.
  std::vector<Joints> inverse(const Pose& tool_pose) const;
  /// The solution closest to ``near``.
  std::optional<Joints> inverse(const Pose& tool_pose, const Joints& near) const;
  bool within_limits(const Joints& q) const;
  /// Links as capsules: column, upper arm, forearm, hand.
  std::array<Capsule, 4> shape(const Joints& q) const;
};

double max_difference(const Joints& a, const Joints& b);
Joints interpolate(const Joints& a, const Joints& b, double t);

}  // namespace pick_place
