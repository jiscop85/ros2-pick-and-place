// What the task needs from a robot. Implemented by the simulator and by the ROS 2 node.
#pragma once

#include <string>
#include <vector>

#include "pick_place_core/behaviour_tree.hpp"
#include "pick_place_core/planning.hpp"

namespace pick_place {

constexpr double kGripperOpen = 0.085;  // distance of the open fingers

/// Box-shaped part standing on the table; ``half`` in its own frame, turned by ``yaw`` about the vertical.
struct Part {
  int id{0};
  Vec3 position;
  double yaw{0};
  Vec3 half;
  Box box() const { return {{position, rot_z(yaw)}, half}; }
};

/// Commands return at once. The matching status function reports kRunning until the command is done.
class Robot {
 public:
  virtual ~Robot() = default;
  virtual double now() const = 0;
  virtual Joints joints() const = 0;
  virtual double gripper_width() const = 0;

  virtual void start_motion(const Trajectory& trajectory) = 0;
  virtual bt::Status motion_status(std::string& reason) = 0;
  virtual void stop_motion() = 0;

  virtual void start_gripper(double width) = 0;
  virtual bt::Status gripper_status() = 0;

  virtual void start_detection() = 0;
  virtual bt::Status detection_status(std::vector<Part>& parts) = 0;
};

}  // namespace pick_place
