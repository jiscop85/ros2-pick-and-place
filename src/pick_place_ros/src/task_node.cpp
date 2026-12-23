// Runs the pick-and-place task on any arm that offers a FollowJointTrajectory and a GripperCommand action.
#include <chrono>
#include <memory>
#include <optional>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "pick_place_core/task.hpp"
#include "pick_place_msgs/msg/task_report.hpp"
#include "pick_place_msgs/srv/detect_parts.hpp"
#include "pick_place_ros/conversions.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace pick_place {

using bt::Status;
using control_msgs::action::FollowJointTrajectory;
using control_msgs::action::GripperCommand;
using pick_place_msgs::srv::DetectParts;

/// The Robot interface on top of ROS. Every command has a deadline, so that a silent controller becomes a failure.
class RosRobot : public Robot {
 public:
  explicit RosRobot(rclcpp::Node& node)
      : node_(node),
        arm_(rclcpp_action::create_client<FollowJointTrajectory>(&node, "arm_controller/follow_joint_trajectory")),
        gripper_(rclcpp_action::create_client<GripperCommand>(&node, "gripper_controller/gripper_cmd")),
        detect_(node.create_client<DetectParts>("detect_parts")) {
    states_ = node.create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", 10, [this](const sensor_msgs::msg::JointState::ConstSharedPtr m) { read(*m); });
  }

  bool ready() const {
    return have_state_ && arm_->action_server_is_ready() && gripper_->action_server_is_ready() &&
           detect_->service_is_ready();
  }
  double now() const override { return node_.now().seconds(); }
  Joints joints() const override { return q_; }
  double gripper_width() const override { return width_; }

  void start_motion(const Trajectory& trajectory) override {
    begin(motion_, 2 * trajectory.back().time + 5);
    motion_goal_.reset();
    FollowJointTrajectory::Goal goal;
    goal.trajectory = to_msg(trajectory);
    rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions options;
    const int id = motion_.id;  // answers to an older command are ignored
    options.goal_response_callback = [this, id](const auto& handle) {
      if (id != motion_.id) return;
      motion_goal_ = handle;
      if (!handle) end(motion_, Status::kFailure, "controller rejected the motion");
    };
    options.result_callback = [this, id](const auto& r) {
      if (id != motion_.id) return;
      const bool ok = r.code == rclcpp_action::ResultCode::SUCCEEDED;
      end(motion_, ok ? Status::kSuccess : Status::kFailure, ok ? "" : r.result->error_string);
    };
    arm_->async_send_goal(goal, options);
  }
  Status motion_status(std::string& reason) override {
    if (expired(motion_)) stop_motion(), end(motion_, Status::kFailure, "controller does not answer");
    reason = motion_.reason;
    return state(motion_);
  }
  void stop_motion() override {
    if (motion_goal_ && motion_.status == Status::kRunning) arm_->async_cancel_goal(motion_goal_);
  }

  void start_gripper(double width) override {
    begin(grip_, 10);
    GripperCommand::Goal goal;
    goal.command.position = width / 2;
    rclcpp_action::Client<GripperCommand>::SendGoalOptions options;
    const int id = grip_.id;
    options.goal_response_callback = [this, id](const auto& handle) {
      if (id == grip_.id && !handle) end(grip_, Status::kFailure, "");
    };
    options.result_callback = [this, id](const auto&) {
      if (id == grip_.id) end(grip_, Status::kSuccess, "");
    };
    gripper_->async_send_goal(goal, options);
  }
  Status gripper_status() override {
    if (expired(grip_)) end(grip_, Status::kFailure, "");
    return state(grip_);
  }

  void start_detection() override {
    begin(look_, 10);
    const int id = look_.id;
    detect_->async_send_request(std::make_shared<DetectParts::Request>(),
                                [this, id](rclcpp::Client<DetectParts>::SharedFuture future) {
                                  if (id != look_.id) return;
                                  parts_.clear();
                                  for (const auto& p : future.get()->parts) parts_.push_back(from_msg(p));
                                  end(look_, Status::kSuccess, "");
                                });
  }
  Status detection_status(std::vector<Part>& parts) override {
    if (expired(look_)) parts_.clear(), end(look_, Status::kSuccess, "");  // nothing seen
    parts = parts_;
    return state(look_);
  }

 private:
  struct Command {
    int id{0};
    Status status{Status::kSuccess};
    std::string reason;
    double deadline{0};
    bool state_is_old{false};  // no joint state has arrived since the command ended
  };

  void begin(Command& c, double timeout) {
    ++c.id;
    c.status = Status::kRunning;
    c.reason.clear();
    c.deadline = now() + timeout;
  }
  static void end(Command& c, Status status, const std::string& reason) {
    c.status = status;
    c.reason = reason;
    c.state_is_old = true;
  }
  bool expired(const Command& c) const { return c.status == Status::kRunning && now() > c.deadline; }
  /// A command counts as finished only when the joint states show its effect; the next plan starts from them.
  static Status state(const Command& c) { return c.state_is_old ? Status::kRunning : c.status; }

  void read(const sensor_msgs::msg::JointState& m) {
    size_t found = 0;
    for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) {
      if (m.name[i] == kFingerJoint) width_ = 2 * m.position[i], ++found;
      for (int j = 0; j < kJoints; ++j)
        if (m.name[i] == joint_names()[j]) q_[j] = m.position[i], ++found;
    }
    if (found < kJoints + 1) return;
    have_state_ = true;
    motion_.state_is_old = grip_.state_is_old = look_.state_is_old = false;
  }

  rclcpp::Node& node_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr arm_;
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_;
  rclcpp::Client<DetectParts>::SharedPtr detect_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr states_;
  rclcpp_action::ClientGoalHandle<FollowJointTrajectory>::SharedPtr motion_goal_;
  Command motion_, grip_, look_;
  std::vector<Part> parts_;
  Joints q_{};
  double width_{0};
  bool have_state_{false};
};

class TaskNode : public rclcpp::Node {
 public:
  TaskNode() : Node("pick_place_task"), robot_(*this) {
    const std::string name = declare_parameter("strategy", "recover");
    const auto strategy = strategy_from(name);
    if (!strategy) throw std::invalid_argument("strategy must be script, restart or recover, not " + name);
    strategy_ = *strategy;
    seed_ = static_cast<unsigned>(declare_parameter("seed", 1));
    exit_when_done_ = declare_parameter("exit_when_done", false);
    report_ = create_publisher<pick_place_msgs::msg::TaskReport>("task_report", rclcpp::QoS(1).transient_local());
    timer_ = create_wall_timer(std::chrono::milliseconds(2), [this] { tick(); });
  }
  bool success() const { return success_; }

 private:
  void tick() {
    if (!task_) {
      if (!robot_.ready()) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for the robot");
        return;
      }
      start_ = robot_.now();
      task_ = std::make_unique<Task>(robot_, standard_cell(), strategy_, seed_);
    }
    const Status status = task_->tick();
    for (; logged_ < task_->events().size(); ++logged_) {
      const Event& e = task_->events()[logged_];
      if (e.ok) {
        RCLCPP_INFO(get_logger(), "%s", e.step.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "%s failed: %s", e.step.c_str(), e.reason.c_str());
      }
    }
    if (status != Status::kRunning) finish(status == Status::kSuccess);
  }

  void finish(bool success) {
    timer_->cancel();
    success_ = success;
    pick_place_msgs::msg::TaskReport report;
    report.success = success;
    report.strategy = to_string(strategy_);
    report.duration = robot_.now() - start_;
    for (const int id : task_->placed()) report.placed.push_back(id);
    for (const Event& e : task_->events()) {
      pick_place_msgs::msg::TaskEvent m;
      m.time = e.time, m.step = e.step, m.ok = e.ok, m.reason = e.reason;
      report.events.push_back(m);
    }
    report_->publish(report);
    RCLCPP_INFO(get_logger(), "%s: %zu parts in place after %.1f s", success ? "done" : "NOT done",
                report.placed.size(), report.duration);
    if (exit_when_done_) rclcpp::shutdown();
  }

  RosRobot robot_;
  Strategy strategy_{Strategy::kRecover};
  unsigned seed_{1};
  bool exit_when_done_{false}, success_{false};
  double start_{0};
  size_t logged_{0};
  std::unique_ptr<Task> task_;
  rclcpp::Publisher<pick_place_msgs::msg::TaskReport>::SharedPtr report_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace pick_place

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<pick_place::TaskNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return node->success() ? 0 : 1;
}
