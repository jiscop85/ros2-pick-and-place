// A small behaviour tree. Nodes are ticked from the outside and never block; every failure keeps its reason.
#pragma once

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace pick_place::bt {

enum class Status { kRunning, kSuccess, kFailure };

/// Receives every finished action: name, status, reason of a failure.
using Observer = std::function<void(const std::string&, Status, const std::string&)>;

class Node {
 public:
  explicit Node(std::string name) : name_(std::move(name)) {}
  virtual ~Node() = default;
  Node(const Node&) = delete;
  Node& operator=(const Node&) = delete;

  virtual Status tick() = 0;
  /// Stops whatever is running, so that the next tick starts from the beginning.
  virtual void halt() = 0;
  const std::string& name() const { return name_; }

 private:
  std::string name_;
};

using NodePtr = std::unique_ptr<Node>;

/// Leaf. ``start`` runs once, then ``update`` until it no longer returns kRunning. ``stop`` runs only when the action
/// is interrupted. ``update`` may write the reason of a failure.
class Action : public Node {
 public:
  struct Callbacks {
    std::function<void()> start;
    std::function<Status(std::string& reason)> update;
    std::function<void()> stop;
  };
  Action(std::string name, Callbacks callbacks, Observer observer = {});
  Status tick() override;
  void halt() override;

 private:
  Callbacks callbacks_;
  Observer observer_;
  bool running_{false};
};

class Composite : public Node {
 public:
  Composite(std::string name, std::vector<NodePtr> children) : Node(std::move(name)), children_(std::move(children)) {}
  void halt() override;

 protected:
  /// Ticks the children in order while they return ``go_on``.
  Status run(Status go_on);

 private:
  std::vector<NodePtr> children_;
  size_t current_{0};
};

/// Succeeds when all children succeed, one after the other.
class Sequence : public Composite {
 public:
  using Composite::Composite;
  Status tick() override { return run(Status::kSuccess); }
};

/// Succeeds with the first child that succeeds.
class Fallback : public Composite {
 public:
  using Composite::Composite;
  Status tick() override { return run(Status::kFailure); }
};

/// Repeats a failing child, at most ``attempts`` times in total.
class Retry : public Node {
 public:
  Retry(std::string name, int attempts, NodePtr child)
      : Node(std::move(name)), attempts_(attempts), child_(std::move(child)) {}
  Status tick() override;
  void halt() override;

 private:
  int attempts_, failed_{0};
  NodePtr child_;
};

/// Checks a condition before every tick of the child and interrupts it as soon as the condition is false.
class Guard : public Node {
 public:
  Guard(std::string name, std::function<bool()> condition, std::string reason, NodePtr child, Observer observer = {});
  Status tick() override;
  void halt() override { child_->halt(); }

 private:
  std::function<bool()> condition_;
  std::string reason_;
  NodePtr child_;
  Observer observer_;
};

/// Runs the child and reports failure, whatever happened. For a clean-up after which the task must be tried again.
class ForceFailure : public Node {
 public:
  explicit ForceFailure(NodePtr child) : Node("then fail"), child_(std::move(child)) {}
  Status tick() override { return child_->tick() == Status::kRunning ? Status::kRunning : Status::kFailure; }
  void halt() override { child_->halt(); }

 private:
  NodePtr child_;
};

template <typename... Nodes>
std::vector<NodePtr> children(Nodes... nodes) {
  std::vector<NodePtr> out;
  (out.push_back(std::move(nodes)), ...);
  return out;
}

}  // namespace pick_place::bt
