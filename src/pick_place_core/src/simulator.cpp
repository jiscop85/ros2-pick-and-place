#include "pick_place_core/simulator.hpp"

#include <algorithm>
#include <utility>

namespace pick_place {

Simulator::Simulator(std::vector<Part> parts, const Joints& start, const Faults& faults, unsigned seed)
    : parts_(std::move(parts)), faults_(faults), rng_(seed), q_(start) {}

void Simulator::step(double dt) {
  time_ += dt;
  if (moving_) {
    const double t = time_ - motion_start_;
    q_ = sample(trajectory_, t);
    if (abort_at_ >= 0 && t >= abort_at_) moving_ = false, aborted_ = true;
    if (held_ >= 0 && slip_at_ >= 0 && t >= slip_at_) drop();
    if (t >= trajectory_.back().time) moving_ = false;
    Scene scene{obstacles_, std::nullopt, 0};
    if (!obstacles_.empty() && clearance(arm_, scene, q_) < 0) ++collisions_;
  }
  const double change = std::clamp(target_width_ - width_, -0.15 * dt, 0.15 * dt);  // finger speed 0.15 m/s
  width_ += change;
  if (!closed_ && target_width_ < kGripperOpen / 2 && held_ < 0) close_on_part();
  if (held_ >= 0) {
    Part& part = parts_[held_];
    const Pose tool = arm_.forward(q_);
    if (target_width_ > held_width() + 0.005) {
      if (tool.p.z > part.half.z + 0.02) {
        drop();  // let go in the air
      } else {
        part.position.z = part.half.z;
        held_ = -1;
      }
    } else {
      width_ = held_width();
      part.position = tool.p + tool.r * Vec3{0, off_centre_, 0};
      part.yaw = std::atan2(tool.r(1, 0), tool.r(0, 0)) - (across_length_ ? 0 : kPi / 2);
    }
  }
}

void Simulator::close_on_part() {
  // The fingers close along the x axis of the tool, across whichever side of the part is closer to that direction.
  const Pose tool = arm_.forward(q_);
  const double close_yaw = std::atan2(tool.r(1, 0), tool.r(0, 0));
  for (size_t i = 0; i < parts_.size(); ++i) {
    Part& part = parts_[i];
    const Vec3 d = rot_z(-close_yaw) * (part.position - tool.p);
    const double off_x = std::abs(std::remainder(part.yaw - close_yaw, kPi)), off_y = kPi / 2 - off_x;
    const bool along_x = off_x < off_y;
    const double turned = std::min(off_x, off_y), across = along_x ? part.half.x : part.half.y;
    const double beside = along_x ? part.half.y : part.half.x;
    const bool in_reach = std::abs(d.y) < beside + 0.01 && std::abs(d.z) < part.half.z;
    if (!in_reach || std::abs(d.x) > across + kGripperOpen / 2 + 0.01) continue;
    if (width_ > 2 * across + 2 * std::abs(d.x)) return;  // the fingers have not touched it yet
    closed_ = true;
    if (std::abs(d.x) < kGripperOpen / 2 - across && turned < 0.25 && std::abs(d.y) < 0.6 * beside) {
      held_ = static_cast<int>(i);
      across_length_ = along_x;
      off_centre_ =
          -d.y;  // closing centres the part between the fingers, but not along them; tool y points the other way
    } else {     // a finger came down on the part or beside its centre: it is pushed away
      part.position = part.position + rot_z(close_yaw) * Vec3{std::copysign(0.012, d.x), 0, 0};
      part.yaw += uniform(-0.3, 0.3);
    }
    return;
  }
}

void Simulator::drop() {
  Part& part = parts_[held_];
  held_ = -1;
  slip_at_ = -1;
  closed_ = true;
  Vec3 p{part.position.x, part.position.y, part.half.z};
  // It comes to rest at the closest free place: not on a wall and not on another part.
  auto free = [&](const Vec3& c) {
    const double r = std::hypot(part.half.x, part.half.y) + 0.045;
    for (const Box& box : obstacles_)
      if (box.pose.p.z > 0 && distance(c, box) < r) return false;
    for (const Part& other : parts_)
      if (&other != &part && std::hypot(c.x - other.position.x, c.y - other.position.y) < r + other.half.x)
        return false;
    return true;
  };
  for (double radius = 0; radius < 0.5; radius += 0.01) {
    const double a = uniform(-kPi, kPi);
    const Vec3 c{p.x + radius * std::cos(a), p.y + radius * std::sin(a), p.z};
    if (free(c)) {
      p = c;
      break;
    }
  }
  part.position = p;
  part.yaw = uniform(-kPi, kPi);
}

void Simulator::start_motion(const Trajectory& trajectory) {
  trajectory_ = trajectory;
  motion_start_ = time_;
  moving_ = true;
  aborted_ = false;
  const double length = trajectory.back().time;
  abort_at_ = happens(faults_.aborted_motion) ? uniform(0.1, 0.9) * length : -1;
  slip_at_ = held_ >= 0 && happens(faults_.slip) ? uniform(0.1, 0.9) * length : -1;
}

bt::Status Simulator::motion_status(std::string& reason) {
  if (moving_) return bt::Status::kRunning;
  if (aborted_) reason = "controller aborted the motion";
  return aborted_ ? bt::Status::kFailure : bt::Status::kSuccess;
}

void Simulator::start_gripper(double width) {
  target_width_ = width;
  if (width > kGripperOpen / 2) closed_ = false;
}

bt::Status Simulator::gripper_status() {
  const bool done = held_ >= 0 ? target_width_ < held_width() : std::abs(width_ - target_width_) < 1e-6;
  return done ? bt::Status::kSuccess : bt::Status::kRunning;
}

bt::Status Simulator::detection_status(std::vector<Part>& parts) {
  if (time_ < detection_ready_) return bt::Status::kRunning;
  if (detector_) {
    parts = detector_(*this, rng_);
    return bt::Status::kSuccess;
  }
  parts.clear();
  for (Part part : parts_) {
    if (happens(faults_.missed_detection)) continue;
    part.position.x += normal(faults_.detection_noise);
    part.position.y += normal(faults_.detection_noise);
    part.yaw += normal(faults_.detection_noise * 10);
    if (happens(faults_.wrong_detection)) {
      const double a = uniform(-kPi, kPi), r = uniform(0.02, 0.04);
      part.position.x += r * std::cos(a), part.position.y += r * std::sin(a);
    }
    parts.push_back(part);
  }
  return bt::Status::kSuccess;
}

}  // namespace pick_place
