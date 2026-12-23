#include "pick_place_ros/conversions.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "rclcpp/duration.hpp"

namespace pick_place {

pick_place_msgs::msg::Part to_msg(const Part& part) {
  pick_place_msgs::msg::Part m;
  m.id = part.id;
  m.pose.position.x = part.position.x;
  m.pose.position.y = part.position.y;
  m.pose.position.z = part.position.z;
  m.pose.orientation.z = std::sin(part.yaw / 2);
  m.pose.orientation.w = std::cos(part.yaw / 2);
  m.half_size.x = part.half.x;
  m.half_size.y = part.half.y;
  m.half_size.z = part.half.z;
  return m;
}

Part from_msg(const pick_place_msgs::msg::Part& m) {
  Part part;
  part.id = m.id;
  part.position = {m.pose.position.x, m.pose.position.y, m.pose.position.z};
  part.yaw = wrap(2 * std::atan2(m.pose.orientation.z, m.pose.orientation.w));
  part.half = {m.half_size.x, m.half_size.y, m.half_size.z};
  return part;
}

trajectory_msgs::msg::JointTrajectory to_msg(const Trajectory& trajectory) {
  trajectory_msgs::msg::JointTrajectory m;
  m.joint_names = joint_names();
  for (const TrajectoryPoint& p : trajectory) {
    trajectory_msgs::msg::JointTrajectoryPoint q;
    q.positions.assign(p.position.begin(), p.position.end());
    q.velocities.assign(p.velocity.begin(), p.velocity.end());
    q.time_from_start = rclcpp::Duration::from_seconds(p.time);
    m.points.push_back(q);
  }
  return m;
}

Trajectory from_msg(const trajectory_msgs::msg::JointTrajectory& m) {
  const auto& names = joint_names();
  std::array<size_t, kJoints> column{};
  if (m.joint_names.size() != names.size()) throw std::invalid_argument("wrong number of joints");
  for (size_t j = 0; j < names.size(); ++j) {
    const auto it = std::find(m.joint_names.begin(), m.joint_names.end(), names[j]);
    if (it == m.joint_names.end()) throw std::invalid_argument("missing " + names[j]);
    column[j] = static_cast<size_t>(it - m.joint_names.begin());
  }
  if (m.points.empty()) throw std::invalid_argument("empty trajectory");
  Trajectory out;
  for (const auto& p : m.points) {
    if (p.positions.size() != names.size() || p.velocities.size() != names.size())
      throw std::invalid_argument("positions and velocities are needed for every joint");
    TrajectoryPoint q;
    q.time = rclcpp::Duration(p.time_from_start).seconds();
    for (size_t j = 0; j < names.size(); ++j)
      q.position[j] = p.positions[column[j]], q.velocity[j] = p.velocities[column[j]];
    if (!out.empty() && q.time <= out.back().time) throw std::invalid_argument("times do not increase");
    out.push_back(q);
  }
  return out;
}

}  // namespace pick_place
