#include "pick_place_core/task.hpp"

#include <algorithm>
#include <set>
#include <utility>

namespace pick_place {

using bt::Status;

std::string to_string(Strategy s) {
  return s == Strategy::kScript ? "script" : s == Strategy::kRestart ? "restart" : "recover";
}

std::optional<Strategy> strategy_from(const std::string& name) {
  for (const Strategy s : {Strategy::kScript, Strategy::kRestart, Strategy::kRecover})
    if (to_string(s) == name) return s;
  return std::nullopt;
}

Cell standard_cell() {
  Cell cell;
  cell.obstacles = {Box{{{0.35, 0, -0.05}, {}}, {0.75, 0.75, 0.05}},    // table, surface at z = 0
                    Box{{{0.50, 0, 0.13}, {}}, {0.20, 0.0125, 0.13}}};  // wall, 26 cm high
  for (int i = 0; i < 3; ++i) cell.destination[i + 1] = {0.36 + 0.12 * i, 0.28, 0};
  return cell;
}

std::vector<Part> random_parts(std::mt19937& rng) {
  std::uniform_real_distribution<double> x(0.33, 0.62), y(-0.38, -0.13), yaw(-kPi, kPi);
  std::uniform_real_distribution<double> length(0.022, 0.032), width(0.014, 0.022), height(0.02, 0.03);
  std::vector<Part> parts;
  while (parts.size() < 3) {
    Part part;
    part.id = static_cast<int>(parts.size()) + 1;
    part.half = {length(rng), width(rng), height(rng)};
    part.position = {x(rng), y(rng), part.half.z};
    part.yaw = yaw(rng);
    const bool free = std::none_of(parts.begin(), parts.end(), [&](const Part& o) {
      return std::hypot(o.position.x - part.position.x, o.position.y - part.position.y) < 0.12;
    });
    if (free) parts.push_back(part);
  }
  return parts;
}

struct Task::Implementation {
  Robot& robot;
  Cell cell;
  Strategy strategy;
  Arm arm;
  std::mt19937 rng;
  std::vector<Event> events;
  std::map<int, Part> seen;  // latest detection of every part
  std::set<int> placed;
  std::optional<Part> held;
  bool detected{false};  // the part of the latest look was in the picture
  std::string planning_error;
  bt::NodePtr root;
  bt::Observer observer;

  Implementation(Robot& r, Cell c, Strategy s, unsigned seed) : robot(r), cell(std::move(c)), strategy(s), rng(seed) {
    observer = [this](const std::string& name, Status status, const std::string& reason) {
      events.push_back({robot.now(), name, status == Status::kSuccess, reason});
    };
    std::vector<bt::NodePtr> parts;
    for (const auto& [id, place] : cell.destination) parts.push_back(handle(id));
    root = std::make_unique<bt::Sequence>("all parts", std::move(parts));
  }

  // ---------------------------------------------------------------- helpers
  /// Obstacles for a motion. The part that is being handled is left out, all other parts are avoided where last seen.
  Scene scene(int id, bool carrying) const {
    Scene s{cell.obstacles, std::nullopt, 0.01};
    for (const auto& [other, part] : seen)
      if (other != id) s.obstacles.push_back(part.box());
    if (carrying && held) s.held = Box{{}, {held->half.y, held->half.x, held->half.z}};
    return s;
  }

  bool holding() const { return held && std::abs(robot.gripper_width() - 2 * held->half.y) < 0.004; }

  bt::NodePtr action(const std::string& name, bt::Action::Callbacks callbacks) {
    return std::make_unique<bt::Action>(name, std::move(callbacks), observer);
  }

  /// A motion whose path is planned when the step starts, from wherever the robot is then.
  bt::NodePtr motion(const std::string& name, std::function<std::optional<Path>()> planner, double speed = 1.0) {
    auto planned = std::make_shared<bool>(false);
    return action(name, {[this, planner = std::move(planner), planned, speed] {
                           planning_error = "no collision-free path";
                           const auto path = planner();
                           *planned = path.has_value();
                           if (path) robot.start_motion(time_path(arm, *path, speed));
                         },
                         [this, planned](std::string& reason) {
                           if (*planned) return robot.motion_status(reason);
                           reason = planning_error;
                           return Status::kFailure;
                         },
                         [this] { robot.stop_motion(); }});
  }

  bt::NodePtr gripper(const std::string& name, double width) {
    return action(name, {[this, width] { robot.start_gripper(width); },
                         [this](std::string&) { return robot.gripper_status(); }, nullptr});
  }

  bt::NodePtr check(const std::string& name, std::function<bool()> condition, std::string reason) {
    return action(name, {nullptr,
                         [condition = std::move(condition), text = std::move(reason)](std::string& r) {
                           if (condition()) return Status::kSuccess;
                           r = text;
                           return Status::kFailure;
                         },
                         nullptr});
  }

  /// A condition that is part of the logic; its failure is not an event.
  bt::NodePtr quiet(std::function<bool()> condition) {
    return std::make_unique<bt::Action>(
        "condition", bt::Action::Callbacks{nullptr,
                                           [condition = std::move(condition)](std::string&) {
                                             return condition() ? Status::kSuccess : Status::kFailure;
                                           },
                                           nullptr});
  }

  /// Looks at the table. Succeeds if the part is seen; with ``at_place`` only if it is where it belongs.
  bt::NodePtr look(const std::string& name, int id, bool at_place) {
    return action(name, {[this] { robot.start_detection(); },
                         [this, id, at_place](std::string& reason) {
                           std::vector<Part> parts;
                           const Status status = robot.detection_status(parts);
                           if (status != Status::kSuccess) return status;
                           bool found = false;
                           for (const Part& part : parts) seen[part.id] = part, found |= part.id == id;
                           detected = found;
                           reason = found ? "part is not at its place" : "part not detected";
                           if (!found || (at_place && !in_place(id))) return Status::kFailure;
                           if (at_place) placed.insert(id);
                           reason.clear();
                           return Status::kSuccess;
                         },
                         nullptr});
  }

  bool in_place(int id) const {
    const Vec3 d = seen.at(id).position - cell.destination.at(id);
    return std::hypot(d.x, d.y) < cell.tolerance;
  }

  // ---------------------------------------------------------------- steps
  /// Both ways to grip the part (turned by 180 degrees) and all arm configurations; the closest reachable one is used.
  std::optional<Path> path_above(int id, const Vec3& target, double yaw, bool carrying) {
    const Joints now = robot.joints();
    const Scene s = scene(id, carrying);
    const Scene bare = scene(id, false);
    std::vector<std::pair<Joints, double>> goals;
    for (const double turn : {0.0, kPi})
      for (const Joints& q : arm.inverse(pointing_down(target + Vec3{0, 0, cell.approach}, wrap(yaw + turn))))
        if (collision_free(arm, s, q) && plan_straight(arm, bare, q, pointing_down(target, wrap(yaw + turn))))
          goals.push_back({q, wrap(yaw + turn)});
    if (goals.empty()) planning_error = "target not reachable";
    std::sort(goals.begin(), goals.end(), [&](const auto& a, const auto& b) {
      return max_difference(a.first, now) < max_difference(b.first, now);
    });
    for (size_t i = 0; i < std::min<size_t>(goals.size(), 3); ++i)
      if (auto path = plan(arm, s, now, goals[i].first, rng)) {
        return path;
      }
    return std::nullopt;
  }

  std::optional<Path> vertical(int id, double height) {
    const Pose tool = arm.forward(robot.joints());
    return plan_straight(arm, scene(id, false), robot.joints(), Pose{{tool.p.x, tool.p.y, height}, tool.r});
  }

  // ---------------------------------------------------------------- the tree of one part
  bt::NodePtr handle(int id) {
    const std::string n = " " + std::to_string(id);
    const Vec3 place = cell.destination.at(id);
    const bool recover = strategy == Strategy::kRecover, checks = strategy != Strategy::kScript;
    // a motion or a look that failed is tried again on the spot, only with recovery
    auto again = [&](bt::NodePtr node) -> bt::NodePtr {
      return recover ? std::make_unique<bt::Retry>("again", 4, std::move(node)) : std::move(node);
    };
    auto height = [this, id] { return seen.at(id).position.z; };

    // The arm itself may hide the part from the camera. With recovery it then moves out of the way and looks again.
    auto see = [&](const std::string& name, bool at_place) -> bt::NodePtr {
      if (!recover) return look(name, id, at_place);
      std::vector<bt::NodePtr> aside;
      aside.push_back(quiet([this] { return !detected; }));
      aside.push_back(again(motion("clear the view of" + n, [this, id] {
        return plan(arm, scene(id, false), robot.joints(), cell.home, rng);
      })));
      aside.push_back(std::make_unique<bt::Retry>("again", 4, look(name, id, at_place)));
      return std::make_unique<bt::Fallback>(
          "see", bt::children(bt::NodePtr(std::make_unique<bt::Retry>("again", 2, look(name, id, at_place))),
                              bt::NodePtr(std::make_unique<bt::Sequence>("from aside", std::move(aside)))));
    };

    std::vector<bt::NodePtr> pick;
    pick.push_back(gripper("open for" + n, kGripperOpen));
    pick.push_back(again(motion("move above" + n, [this, id, height] {
      const Part& part = seen.at(id);
      return path_above(id, {part.position.x, part.position.y, height()}, part.yaw + kPi / 2, false);
    })));
    pick.push_back(again(motion("go down to" + n, [this, id, height] { return vertical(id, height()); }, 0.5)));
    pick.push_back(action("close on" + n, {[this, id] {
                                             held = seen.at(id);
                                             robot.start_gripper(0.0);
                                           },
                                           [this](std::string&) { return robot.gripper_status(); }, nullptr}));
    if (checks) pick.push_back(check("feel" + n, [this] { return holding(); }, "gripper closed without the part"));

    std::vector<bt::NodePtr> carry;
    carry.push_back(again(motion("lift" + n, [this, id, height] { return vertical(id, height() + cell.approach); })));
    carry.push_back(again(motion("carry" + n, [this, id, place, height] {
      return path_above(id, {place.x, place.y, height()}, kPi / 2, true);
    })));
    carry.push_back(again(motion("put down" + n, [this, id, height] { return vertical(id, height()); }, 0.5)));
    bt::NodePtr carrying = std::make_unique<bt::Sequence>("transport" + n, std::move(carry));
    if (checks)
      carrying = std::make_unique<bt::Guard>(
          "hold" + n, [this] { return holding(); }, "part lost on the way", std::move(carrying), observer);
    pick.push_back(std::move(carrying));
    pick.push_back(gripper("release" + n, kGripperOpen));
    pick.push_back(again(motion("leave" + n, [this, id, height] {
      held.reset();
      return vertical(id, height() + cell.approach);
    })));
    pick.push_back(see("verify" + n, true));
    bt::NodePtr work = std::make_unique<bt::Sequence>("work" + n, std::move(pick));
    if (checks)  // after a failure the part may already be where it belongs
      work = std::make_unique<bt::Fallback>("needed", bt::children(quiet([this, id] {
                                                                     if (!in_place(id)) return false;
                                                                     placed.insert(id);
                                                                     return true;
                                                                   }),
                                                                   std::move(work)));
    bt::NodePtr once =
        std::make_unique<bt::Sequence>("part" + n, bt::children(see("look for" + n, false), std::move(work)));

    if (!checks) return keep_going(std::move(once));
    // After a failure: back to a safe height with an open gripper. Without local repair, all the way home.
    std::vector<bt::NodePtr> clean;
    clean.push_back(gripper("let go of" + n, kGripperOpen));
    clean.push_back(std::make_unique<bt::Retry>(
        "again", 4,
        motion(recover ? "retreat from" + n : "go home after" + n, [this, id, recover]() -> std::optional<Path> {
          held.reset();
          const Pose tool = arm.forward(robot.joints());
          const double safe = 0.03 + cell.approach;
          Path path{robot.joints()};
          if (tool.p.z < safe)
            if (const auto up = vertical(id, safe)) path = *up;
          if (recover) return path;
          const auto home = plan(arm, scene(id, false), path.back(), cell.home, rng);
          if (!home) return std::nullopt;
          path.insert(path.end(), home->begin() + 1, home->end());
          return path;
        })));
    bt::NodePtr attempt = std::make_unique<bt::Fallback>(
        "attempt" + n,
        bt::children(std::move(once), bt::NodePtr(std::make_unique<bt::ForceFailure>(
                                          std::make_unique<bt::Sequence>("clean up", std::move(clean))))));
    return keep_going(std::make_unique<bt::Retry>("attempts" + n, 6, std::move(attempt)));
  }

  /// A part that cannot be handled must not keep the others waiting; the end result counts it as missing.
  bt::NodePtr keep_going(bt::NodePtr node) {
    return std::make_unique<bt::Fallback>(
        "next", bt::children(std::move(node), bt::NodePtr(std::make_unique<bt::Action>(
                                                  "give up", bt::Action::Callbacks{nullptr,
                                                                                   [this](std::string&) {
                                                                                     held.reset();
                                                                                     return Status::kSuccess;
                                                                                   },
                                                                                   nullptr}))));
  }
};

Task::Task(Robot& robot, Cell cell, Strategy strategy, unsigned seed)
    : impl_(std::make_unique<Implementation>(robot, std::move(cell), strategy, seed)) {}
Task::~Task() = default;

Status Task::tick() {
  const Status status = impl_->root->tick();
  if (status == Status::kRunning) return status;
  return impl_->placed.size() == impl_->cell.destination.size() ? Status::kSuccess : Status::kFailure;
}

void Task::stop() { impl_->root->halt(); }
const std::vector<Event>& Task::events() const { return impl_->events; }
std::vector<int> Task::placed() const { return {impl_->placed.begin(), impl_->placed.end()}; }

}  // namespace pick_place
