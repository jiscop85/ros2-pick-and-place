// Kinematic simulation of the cell with the faults that make real cells stop: noisy and wrong detections, missed
// grasps, parts that slip out of the gripper, aborted motions. No contact forces.
#pragma once

#include <functional>
#include <random>
#include <utility>
#include <vector>

#include "pick_place_core/robot.hpp"

namespace pick_place {

struct Faults {
  double detection_noise{0.0015};  // standard deviation of the position [m]; angle: 0.015 rad
  double wrong_detection{0};       // probability that a part is reported 20 to 40 mm away
  double missed_detection{0};      // probability that a part is not reported
  double slip{0};                  // probability that a part falls while it is carried
  double aborted_motion{0};        // probability that the controller stops in the middle of a motion
};

class Simulator : public Robot {
 public:
  Simulator(std::vector<Part> parts, const Joints& start, const Faults& faults, unsigned seed);

  /// Sees the parts from now on with ``detector``, for example a simulated camera, instead of the noisy true poses.
  using Detector = std::function<std::vector<Part>(const Simulator&, std::mt19937&)>;
  void use_detector(Detector detector) { detector_ = std::move(detector); }

  /// Moves the world forward.
  void step(double dt);
  const std::vector<Part>& parts() const { return parts_; }
  bool holding() const { return held_ >= 0; }
  int collisions() const { return collisions_; }
  /// Obstacles for the check of the executed motion; the simulator counts every sample that touches one.
  void watch(std::vector<Box> obstacles) { obstacles_ = std::move(obstacles); }

  double now() const override { return time_; }
  Joints joints() const override { return q_; }
  double gripper_width() const override { return width_; }
  void start_motion(const Trajectory& trajectory) override;
  bt::Status motion_status(std::string& reason) override;
  void stop_motion() override { moving_ = false; }
  void start_gripper(double width) override;
  bt::Status gripper_status() override;
  void start_detection() override { detection_ready_ = time_ + 0.3; }
  bt::Status detection_status(std::vector<Part>& parts) override;

 private:
  double uniform(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng_); }
  double normal(double s) { return s > 0 ? std::normal_distribution<double>(0, s)(rng_) : 0.0; }
  bool happens(double probability) { return uniform(0, 1) < probability; }
  void close_on_part();
  double held_width() const { return 2 * (across_length_ ? parts_[held_].half.x : parts_[held_].half.y); }
  void drop();

  Arm arm_;
  std::vector<Part> parts_;
  std::vector<Box> obstacles_;
  Faults faults_;
  std::mt19937 rng_;
  Joints q_;
  double time_{0}, width_{kGripperOpen}, target_width_{kGripperOpen}, detection_ready_{0};
  Trajectory trajectory_;
  double motion_start_{0}, abort_at_{-1}, slip_at_{-1};
  bool moving_{false}, aborted_{false}, closed_{false};
  int held_{-1}, collisions_{0};
  bool across_length_{false};  // the fingers hold the part across its x axis instead of its y axis
  double off_centre_{0};       // distance of the held part's centre from the fingers, along the fingers
  Detector detector_;
};

}  // namespace pick_place
