#pragma once

#include <array>
#include <string>
#include <vector>

#include "pick_place_core/robot.hpp"
#include "pick_place_msgs/msg/part.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace pick_place {

inline const std::vector<std::string>& joint_names() {
  static const std::vector<std::string> names{"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
  return names;
}
inline constexpr char kFingerJoint[] = "finger_joint";  // half the distance between the fingers

pick_place_msgs::msg::Part to_msg(const Part& part);
Part from_msg(const pick_place_msgs::msg::Part& msg);
trajectory_msgs::msg::JointTrajectory to_msg(const Trajectory& trajectory);
/// Throws std::invalid_argument if the joints are not the arm's joints or the times do not increase.
Trajectory from_msg(const trajectory_msgs::msg::JointTrajectory& msg);

}  // namespace pick_place
