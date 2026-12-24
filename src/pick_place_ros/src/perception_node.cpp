// Finds the parts in the images of a colour and depth camera and offers the result as a service.
//
// In:  camera/color/image_raw (rgb8), camera/depth/image_raw (32FC1, metres), camera/color/camera_info, joint_states
// Out: detect_parts (service), detected_parts (the latest result, to look at)
#include <cstring>
#include <deque>
#include <functional>
#include <memory>

#include "pick_place_core/perception.hpp"
#include "pick_place_msgs/msg/part_array.hpp"
#include "pick_place_msgs/srv/detect_parts.hpp"
#include "pick_place_ros/conversions.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace pick_place {

using pick_place_msgs::srv::DetectParts;
using sensor_msgs::msg::Image;

class PerceptionNode : public rclcpp::Node {
 public:
  PerceptionNode() : Node("perception") {
    camera_ = cell_camera();  // position and direction come from the calibration, the lens from camera_info
    const auto eye = declare_parameter("camera_position", std::vector<double>{});
    const auto target = declare_parameter("camera_target", std::vector<double>{});
    if (eye.size() == 3 && target.size() == 3)
      camera_.pose = looking_at({eye[0], eye[1], eye[2]}, {target[0], target[1], target[2]});

    const auto qos = rclcpp::SensorDataQoS().reliable();
    info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "camera/color/camera_info", qos, [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {
          camera_.width = static_cast<int>(m->width), camera_.height = static_cast<int>(m->height);
          camera_.fx = m->k[0], camera_.cx = m->k[2], camera_.fy = m->k[4], camera_.cy = m->k[5];
          have_info_ = true;
        });
    states_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", 50, [this](const sensor_msgs::msg::JointState::ConstSharedPtr m) { remember(*m); });
    colour_ = create_subscription<Image>("camera/color/image_raw", qos, [this](const Image::ConstSharedPtr m) {
      latest_colour_ = m;
      look();
    });
    depth_ = create_subscription<Image>("camera/depth/image_raw", qos, [this](const Image::ConstSharedPtr m) {
      latest_depth_ = m;
      look();
    });
    result_ = create_publisher<pick_place_msgs::msg::PartArray>("detected_parts", 10);
    service_ = create_service<DetectParts>(
        "detect_parts", [this](const std::shared_ptr<rclcpp::Service<DetectParts>> service,
                               const std::shared_ptr<rmw_request_id_t> id, const DetectParts::Request::SharedPtr) {
          // The answer waits for a picture that was taken after the question.
          asked_ = now();
          answer_ = [service, id](DetectParts::Response& r) { service->send_response(*id, r); };
        });
  }

 private:
  void remember(const sensor_msgs::msg::JointState& m) {
    Joints q{};
    int found = 0;
    for (size_t i = 0; i < m.name.size() && i < m.position.size(); ++i)
      for (int j = 0; j < kJoints; ++j)
        if (m.name[i] == joint_names()[j]) q[j] = m.position[i], ++found;
    if (found < kJoints) return;
    past_.push_back({rclcpp::Time(m.header.stamp), q});
    if (past_.size() > 200) past_.pop_front();
  }

  void look() {
    if (!answer_ || !have_info_ || past_.empty() || !latest_colour_ || !latest_depth_) return;
    const Image &colour = *latest_colour_, &depth = *latest_depth_;
    if (colour.header.stamp != depth.header.stamp || rclcpp::Time(colour.header.stamp) < asked_) return;
    const auto w = static_cast<uint32_t>(camera_.width), h = static_cast<uint32_t>(camera_.height);
    if (colour.encoding != "rgb8" || depth.encoding != "32FC1" || colour.width != w || colour.height != h ||
        depth.width != w || depth.height != h || colour.step != 3 * w || depth.step != 4 * w || depth.is_bigendian) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "images must be rgb8 and 32FC1, %u x %u, without gaps", w,
                            h);
      return;
    }
    RgbdImage image{camera_.width, camera_.height, colour.data, std::vector<float>(depth.data.size() / sizeof(float))};
    std::memcpy(image.depth.data(), depth.data.data(), depth.data.size());

    // The arm is cut out of the picture where it was when the picture was taken.
    const rclcpp::Time stamp(colour.header.stamp);
    const auto* at = &past_.front();
    for (const auto& s : past_)
      if (std::abs((s.first - stamp).seconds()) < std::abs((at->first - stamp).seconds())) at = &s;

    const Detection found = find_parts(image, camera_, Arm{}, at->second);
    for (const auto& [id, reason] : found.rejected)
      RCLCPP_INFO(get_logger(), "part %d not used: %s", id, reason.c_str());
    DetectParts::Response response;
    for (const Part& p : found.parts) response.parts.push_back(to_msg(p));
    pick_place_msgs::msg::PartArray copy;
    copy.parts = response.parts;
    result_->publish(copy);
    answer_(response);
    answer_ = nullptr;
  }

  Camera camera_;
  bool have_info_{false};
  std::deque<std::pair<rclcpp::Time, Joints>> past_;
  Image::ConstSharedPtr latest_colour_, latest_depth_;
  rclcpp::Time asked_{0, 0, RCL_ROS_TIME};
  std::function<void(DetectParts::Response&)> answer_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr states_;
  rclcpp::Subscription<Image>::SharedPtr colour_, depth_;
  rclcpp::Publisher<pick_place_msgs::msg::PartArray>::SharedPtr result_;
  rclcpp::Service<DetectParts>::SharedPtr service_;
};

}  // namespace pick_place

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pick_place::PerceptionNode>());
  rclcpp::shutdown();
}
