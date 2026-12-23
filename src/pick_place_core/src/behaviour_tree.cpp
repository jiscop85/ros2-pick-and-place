#include "pick_place_core/behaviour_tree.hpp"

namespace pick_place::bt {

Action::Action(std::string name, Callbacks callbacks, Observer observer)
    : Node(std::move(name)), callbacks_(std::move(callbacks)), observer_(std::move(observer)) {}

Status Action::tick() {
  if (!running_) {
    running_ = true;
    if (callbacks_.start) callbacks_.start();
  }
  std::string reason;
  const Status status = callbacks_.update(reason);
  if (status != Status::kRunning) {
    running_ = false;
    if (observer_) observer_(name(), status, reason);
  }
  return status;
}

void Action::halt() {
  if (running_ && callbacks_.stop) callbacks_.stop();
  running_ = false;
}

void Composite::halt() {
  if (current_ < children_.size()) children_[current_]->halt();
  current_ = 0;
}

Status Composite::run(Status go_on) {
  while (current_ < children_.size()) {
    const Status status = children_[current_]->tick();
    if (status == Status::kRunning) return status;
    if (status != go_on) {
      current_ = 0;
      return status;
    }
    ++current_;
  }
  current_ = 0;
  return go_on;
}

Status Retry::tick() {
  while (true) {
    const Status status = child_->tick();
    if (status == Status::kRunning) return status;
    if (status == Status::kSuccess || ++failed_ >= attempts_) {
      failed_ = 0;
      return status;
    }
  }
}

void Retry::halt() {
  child_->halt();
  failed_ = 0;
}

Guard::Guard(std::string name, std::function<bool()> condition, std::string reason, NodePtr child, Observer observer)
    : Node(std::move(name)),
      condition_(std::move(condition)),
      reason_(std::move(reason)),
      child_(std::move(child)),
      observer_(std::move(observer)) {}

Status Guard::tick() {
  if (!condition_()) {
    child_->halt();
    if (observer_) observer_(name(), Status::kFailure, reason_);
    return Status::kFailure;
  }
  return child_->tick();
}

}  // namespace pick_place::bt
