// The job: bring every part to its place on the other side of a wall.
#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pick_place_core/robot.hpp"

namespace pick_place {

/// How the task reacts when something goes wrong.
enum class Strategy {
  kScript,   // fixed list of steps; a failed step ends the work on this part
  kRestart,  // checks every step; after a failure the part is started again from the beginning
  kRecover   // behaviour tree: repairs the failed step where it can, restarts only where it must
};
std::string to_string(Strategy s);
std::optional<Strategy> strategy_from(const std::string& name);

struct Cell {
  std::vector<Box> obstacles;       // table and wall
  std::map<int, Vec3> destination;  // part id -> centre of its place on the table
  Joints home{0, 0.2, 1.5, 0, 1.4, 0};
  double approach{0.13};    // height above a part from which the tool goes straight down
  double tolerance{0.015};  // a part counts as placed within this distance
};
/// The standard cell: three places behind a wall.
Cell standard_cell();
/// Three parts at random free positions on the picking side.
std::vector<Part> random_parts(std::mt19937& rng);

struct Event {
  double time;
  std::string step;
  bool ok;
  std::string reason;
};

class Task {
 public:
  Task(Robot& robot, Cell cell, Strategy strategy, unsigned seed);
  ~Task();
  /// Call regularly until it no longer returns kRunning. Success: every part was seen at its place.
  bt::Status tick();
  void stop();
  const std::vector<Event>& events() const;
  /// Ids of the parts that the task believes to be in place.
  std::vector<int> placed() const;

 private:
  struct Implementation;
  std::unique_ptr<Implementation> impl_;
};

}  // namespace pick_place
