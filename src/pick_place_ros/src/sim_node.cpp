// The simulated cell behind the interfaces of a real one: trajectory action, gripper action, joint states, and a colour
// and depth camera. The other nodes cannot tell the difference. Without the camera it offers the detection service
// itself, from the true positions and with injected faults.
#include <cstring>
#include <memory>
#include <optional>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "pick_place_core/camera.hpp"
#include "pick_place_core/simulator.hpp"
#include "pick_place_core/task.hpp"
#include "pick_place_msgs/msg/part_array.hpp"
#include "pick_place_msgs/srv/detect_parts.hpp"
#include "pick_place_ros/conversions.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace pick_place {

using control_msgs::action::FollowJointTrajectory;
using control_msgs::action::GripperCommand;
using pick_place_msgs::srv::DetectParts;

class SimNode : public rclcpp::Node {
 public:
  SimNode() : Node("sim_cell") {
    Faults faults;
    faults.detection_noise = declare_parameter("detection_noise", faults.detection_noise);
    faults.wrong_detection = declare_parameter("wrong_detection", 0.0);
    faults.missed_detection = declare_parameter("missed_detection", 0.0);
    faults.slip = declare_parameter("slip", 0.0);
    faults.aborted_motion = declare_parameter("aborted_motion", 0.0);
    const auto seed = static_cast<unsigned>(declare_parameter("seed", 1));
    const double speed = declare_parameter("speed", 1.0);  // simulated seconds per real second
    std::mt19937 rng(seed);
    sim_ = std::make_unique<Simulator>(random_parts(rng), cell_.home, faults, seed);
    sim_->watch(cell_.obstacles);

    clock_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    states_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    truth_ = create_publisher<pick_place_msgs::msg::PartArray>("true_parts", 10);
    markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("scene", 10);
    if (declare_parameter("camera", true)) {
      const auto qos = rclcpp::SensorDataQoS().reliable();
      colour_ = create_publisher<sensor_msgs::msg::Image>("camera/color/image_raw", qos);
      depth_ = create_publisher<sensor_msgs::msg::Image>("camera/depth/image_raw", qos);
      info_ = create_publisher<sensor_msgs::msg::CameraInfo>("camera/color/camera_info", qos);
      noise_.seed(seed + 1);
    } else {
      detect_ = create_service<DetectParts>(
          "detect_parts", [this](const std::shared_ptr<rclcpp::Service<DetectParts>> service,
                                 const std::shared_ptr<rmw_request_id_t> id, const DetectParts::Request::SharedPtr) {
            sim_->start_detection();
            answer_ = [service, id](DetectParts::Response& r) { service->send_response(*id, r); };
          });
    }
    arm_ = rclcpp_action::create_server<FollowJointTrajectory>(
        this, "arm_controller/follow_joint_trajectory",
        [this](const rclcpp_action::GoalUUID&, FollowJointTrajectory::Goal::ConstSharedPtr goal) {
          return accept(*goal);
        },
        [](const std::shared_ptr<ArmHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](const std::shared_ptr<ArmHandle> handle) {
          sim_->start_motion(from_msg(handle->get_goal()->trajectory));
          motion_ = handle;
        });
    gripper_ = rclcpp_action::create_server<GripperCommand>(
        this, "gripper_controller/gripper_cmd",
        [this](const rclcpp_action::GoalUUID&, GripperCommand::Goal::ConstSharedPtr) {
          return grip_ ? rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<GripperHandle>) { return rclcpp_action::CancelResponse::REJECT; },
        [this](const std::shared_ptr<GripperHandle> handle) {
          sim_->start_gripper(2 * handle->get_goal()->command.position);
          grip_ = handle;
        });
    timer_ = create_wall_timer(std::chrono::duration<double>(kStep / speed), [this] { step(); });
  }

 private:
  using ArmHandle = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;
  using GripperHandle = rclcpp_action::ServerGoalHandle<GripperCommand>;
  static constexpr double kStep = 0.01;

  rclcpp_action::GoalResponse accept(const FollowJointTrajectory::Goal& goal) {
    std::string problem = motion_ ? "another motion is running" : "";
    try {
      const Trajectory t = from_msg(goal.trajectory);
      if (max_difference(t.front().position, sim_->joints()) > 0.01) problem = "does not start at the current position";
    } catch (const std::invalid_argument& e) {
      problem = e.what();
    }
    if (problem.empty()) return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    RCLCPP_WARN(get_logger(), "trajectory rejected: %s", problem.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  void step() {
    sim_->step(kStep);
    const rclcpp::Time now(static_cast<int64_t>(sim_->now() * 1e9), RCL_ROS_TIME);
    rosgraph_msgs::msg::Clock clock;
    clock.clock = now;
    clock_->publish(clock);
    sensor_msgs::msg::JointState state;
    state.header.stamp = now;
    state.name = joint_names();
    const Joints q = sim_->joints();
    state.position.assign(q.begin(), q.end());
    state.name.push_back(kFingerJoint);
    state.position.push_back(sim_->gripper_width() / 2);
    states_->publish(state);
    finish_motion();
    finish_gripper();
    finish_detection();
    if (++count_ % 10 == 0) publish_scene(now);
    if (colour_ && count_ % 25 == 0) publish_images(now);  // 4 pictures per second
  }

  void finish_motion() {
    if (!motion_) return;
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    if (motion_->is_canceling()) {
      sim_->stop_motion();
      motion_->canceled(result);
    } else {
      const bt::Status status = sim_->motion_status(result->error_string);
      if (status == bt::Status::kRunning) return;
      if (status == bt::Status::kSuccess) {
        motion_->succeed(result);
      } else {
        result->error_code = FollowJointTrajectory::Result::PATH_TOLERANCE_VIOLATED;
        motion_->abort(result);
      }
    }
    motion_.reset();
  }

  void finish_gripper() {
    if (!grip_ || sim_->gripper_status() == bt::Status::kRunning) return;
    auto result = std::make_shared<GripperCommand::Result>();
    result->position = sim_->gripper_width() / 2;
    result->stalled = sim_->holding();
    result->reached_goal = !result->stalled;
    grip_->succeed(result);
    grip_.reset();
  }

  void finish_detection() {
    std::vector<Part> parts;
    if (!answer_ || sim_->detection_status(parts) == bt::Status::kRunning) return;
    DetectParts::Response response;
    for (const Part& p : parts) response.parts.push_back(to_msg(p));
    answer_(response);
    answer_ = nullptr;
  }

  void publish_images(const rclcpp::Time& now) {
    const RgbdImage image =
        render(camera_, cell_solids(cell_, sim_->parts(), sim_->joints(), sim_->gripper_width()), {}, noise_);
    sensor_msgs::msg::CameraInfo info;
    info.header.stamp = now;
    info.header.frame_id = "camera_optical_frame";
    info.width = static_cast<uint32_t>(camera_.width), info.height = static_cast<uint32_t>(camera_.height);
    info.distortion_model = "plumb_bob";
    info.d.assign(5, 0.0);
    info.k = {camera_.fx, 0, camera_.cx, 0, camera_.fy, camera_.cy, 0, 0, 1};
    info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    info.p = {camera_.fx, 0, camera_.cx, 0, 0, camera_.fy, camera_.cy, 0, 0, 0, 1, 0};
    info_->publish(info);
    sensor_msgs::msg::Image m;
    m.header = info.header;
    m.width = info.width, m.height = info.height;
    m.encoding = "rgb8";
    m.step = 3 * m.width;
    m.data = image.rgb;
    colour_->publish(m);
    m.encoding = "32FC1";
    m.step = 4 * m.width;
    m.data.resize(image.depth.size() * sizeof(float));
    std::memcpy(m.data.data(), image.depth.data(), m.data.size());
    depth_->publish(m);
  }

  void publish_scene(const rclcpp::Time& now) {
    pick_place_msgs::msg::PartArray truth;
    visualization_msgs::msg::MarkerArray scene;
    auto box = [&](const Vec3& p, double yaw, const Vec3& half, std::array<float, 4> colour) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "base_link";
      m.header.stamp = now;
      m.id = static_cast<int>(scene.markers.size());
      m.type = visualization_msgs::msg::Marker::CUBE;
      m.pose = to_msg(Part{0, p, yaw, half}).pose;
      m.scale.x = 2 * half.x, m.scale.y = 2 * half.y, m.scale.z = 2 * half.z;
      m.color.r = colour[0], m.color.g = colour[1], m.color.b = colour[2], m.color.a = colour[3];
      scene.markers.push_back(m);
    };
    for (const Box& b : cell_.obstacles) box(b.pose.p, 0, b.half, {0.55F, 0.6F, 0.65F, 1});
    for (const auto& [id, p] : cell_.destination)
      box({p.x, p.y, 0.001}, 0, {0.045, 0.045, 0.001}, {0.2F, 0.7F, 0.4F, 1});
    for (const Part& p : sim_->parts()) {
      truth.parts.push_back(to_msg(p));
      box(p.position, p.yaw, p.half, {0.95F, 0.6F, 0.2F, 1});
    }
    truth_->publish(truth);
    markers_->publish(scene);
  }

  Cell cell_ = standard_cell();
  Camera camera_ = cell_camera();
  std::mt19937 noise_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr colour_, depth_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  std::unique_ptr<Simulator> sim_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr states_;
  rclcpp::Publisher<pick_place_msgs::msg::PartArray>::SharedPtr truth_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
  rclcpp::Service<DetectParts>::SharedPtr detect_;
  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr arm_;
  rclcpp_action::Server<GripperCommand>::SharedPtr gripper_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<ArmHandle> motion_;
  std::shared_ptr<GripperHandle> grip_;
  std::function<void(DetectParts::Response&)> answer_;
  int count_{0};
};

}  // namespace pick_place

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pick_place::SimNode>());
  rclcpp::shutdown();
}
