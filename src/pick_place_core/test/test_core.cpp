#include <gtest/gtest.h>

#include <algorithm>

#include "pick_place_core/simulator.hpp"
#include "pick_place_core/task.hpp"

using namespace pick_place;
using bt::Status;

namespace {
Joints random_joints(const Arm& arm, std::mt19937& rng) {
  Joints q;
  for (int i = 0; i < kJoints; ++i) q[i] = std::uniform_real_distribution<double>(arm.lower[i], arm.upper[i])(rng);
  return q;
}
}  // namespace

// ---------------------------------------------------------------- arm
TEST(Arm, StraightUpAtZero) {
  const Arm arm;
  const Pose p = arm.forward({});
  EXPECT_NEAR(p.p.z, arm.shoulder_height + arm.upper_arm + arm.forearm + arm.tool, 1e-12);
  EXPECT_NEAR(std::hypot(p.p.x, p.p.y), 0, 1e-12);
}

TEST(Arm, EveryInverseSolutionReachesTheTarget) {
  const Arm arm;
  std::mt19937 rng(1);
  int found = 0;
  for (int i = 0; i < 2000; ++i) {
    const Joints q = random_joints(arm, rng);
    const Pose target = arm.forward(q);
    bool original = false;
    for (const Joints& s : arm.inverse(target)) {
      const Pose p = arm.forward(s);
      EXPECT_LT((p.p - target.p).norm(), 1e-9);
      EXPECT_LT(angle_between(p.r, target.r), 1e-7);
      EXPECT_TRUE(arm.within_limits(s));
      original |= max_difference(s, q) < 1e-6;
      ++found;
    }
    EXPECT_TRUE(original) << "the configuration the pose came from is missing";
  }
  EXPECT_GT(found, 4000);
}

TEST(Arm, OutOfReachHasNoSolution) { EXPECT_TRUE(Arm{}.inverse(pointing_down({1.5, 0, 0.1}, 0)).empty()); }

// ---------------------------------------------------------------- geometry
TEST(Geometry, DistancesAgreeWithDenseSampling) {
  std::mt19937 rng(2);
  std::uniform_real_distribution<double> u(-1, 1);
  auto point = [&] { return Vec3{u(rng), u(rng), u(rng)}; };
  for (int i = 0; i < 300; ++i) {
    const Box box{{point(), rot_z(u(rng) * 3) * rot_y(u(rng) * 3)}, {0.3, 0.1, 0.2}};
    const Capsule a{point(), point(), 0.05}, b{point(), point(), 0.02};
    double to_box = 9, to_capsule = 9;
    for (int k = 0; k <= 400; ++k) {
      const Vec3 p = a.a + (a.b - a.a) * (k / 400.0);
      to_box = std::min(to_box, distance(p, box) - a.radius);
      for (int m = 0; m <= 400; ++m)
        to_capsule = std::min(to_capsule, (p - b.a - (b.b - b.a) * (m / 400.0)).norm() - a.radius - b.radius);
    }
    EXPECT_NEAR(distance(a, box), to_box, 5e-3);
    EXPECT_LE(distance(a, box), to_box + 1e-9);
    EXPECT_NEAR(distance(a, b), to_capsule, 5e-3);
    EXPECT_LE(distance(a, b), to_capsule + 1e-9);
  }
}

// ---------------------------------------------------------------- planning
TEST(Planning, GoesAroundTheWall) {
  const Arm arm;
  const Cell cell = standard_cell();
  const Scene scene{cell.obstacles, std::nullopt, 0.01};
  std::mt19937 rng(3);
  // both sides, close to the wall and low: the direct way is blocked
  const auto a = arm.inverse(pointing_down({0.5, -0.15, 0.12}, 0), cell.home);
  const auto b = arm.inverse(pointing_down({0.5, 0.15, 0.12}, 0), cell.home);
  ASSERT_TRUE(a && b);
  EXPECT_FALSE(path_free(arm, scene, *a, *b));
  for (int i = 0; i < 20; ++i) {
    const auto path = plan(arm, scene, *a, *b, rng);
    ASSERT_TRUE(path);
    EXPECT_LT(max_difference(path->front(), *a) + max_difference(path->back(), *b), 1e-9);
    const Trajectory t = time_path(arm, *path);
    for (double s = 0; s <= t.back().time; s += 0.01) EXPECT_GT(clearance(arm, scene, sample(t, s)), 0);
  }
}

TEST(Planning, NoPathIntoAnObstacle) {
  const Arm arm;
  const Cell cell = standard_cell();
  std::mt19937 rng(4);
  const auto inside = arm.inverse(pointing_down({0.5, 0, 0.1}, 0.5), cell.home);
  ASSERT_TRUE(inside);
  EXPECT_FALSE(plan(arm, {cell.obstacles, std::nullopt, 0.01}, cell.home, *inside, rng));
}

TEST(Planning, StraightMoveStaysOnTheLine) {
  const Arm arm;
  const Pose from = pointing_down({0.45, -0.2, 0.2}, 0.7), to = pointing_down({0.45, -0.2, 0.05}, 0.7);
  const auto start = arm.inverse(from, standard_cell().home);
  ASSERT_TRUE(start);
  const auto path = plan_straight(arm, {}, *start, to);
  ASSERT_TRUE(path);
  const Trajectory t = time_path(arm, *path);
  for (double s = 0; s <= t.back().time; s += 0.01) {
    const Pose p = arm.forward(sample(t, s));
    EXPECT_LT(std::hypot(p.p.x - 0.45, p.p.y + 0.2), 5e-4);
    EXPECT_LT(angle_between(p.r, to.r), 5e-3);
  }
}

TEST(Planning, TimingRespectsTheLimits) {
  const Arm arm;
  const Cell cell = standard_cell();
  std::mt19937 rng(5);
  for (int i = 0; i < 30; ++i) {
    Joints goal;
    do goal = random_joints(arm, rng);
    while (!collision_free(arm, {cell.obstacles, std::nullopt, 0.01}, goal));
    const auto path = plan(arm, {cell.obstacles, std::nullopt, 0.01}, cell.home, goal, rng);
    if (!path) continue;
    const Trajectory t = time_path(arm, *path);
    EXPECT_LT(max_difference(t.back().position, goal), 1e-9);
    for (size_t k = 1; k < t.size(); ++k) {
      const double dt = t[k].time - t[k - 1].time;
      ASSERT_GT(dt, 0);
      for (int j = 0; j < kJoints; ++j) {
        EXPECT_LE(std::abs(t[k].velocity[j]), arm.max_velocity[j]);
        EXPECT_LE(std::abs(t[k].position[j] - t[k - 1].position[j]) / dt, arm.max_velocity[j]);
      }
    }
  }
}

// ---------------------------------------------------------------- behaviour tree
namespace {
bt::NodePtr scripted(const std::string& name, std::vector<Status> results, std::vector<std::string>& log) {
  auto i = std::make_shared<size_t>(0);
  return std::make_unique<bt::Action>(
      name, bt::Action::Callbacks{[&log, name] { log.push_back(name); },
                                  [i, results](std::string&) { return results[std::min((*i)++, results.size() - 1)]; },
                                  [&log, name] { log.push_back("stop " + name); }});
}
constexpr Status R = Status::kRunning, S = Status::kSuccess, F = Status::kFailure;
}  // namespace

TEST(BehaviourTree, SequenceContinuesWhereItWas) {
  std::vector<std::string> log;
  bt::Sequence s("s", bt::children(scripted("a", {R, S}, log), scripted("b", {S}, log)));
  EXPECT_EQ(s.tick(), R);
  EXPECT_EQ(s.tick(), S);
  EXPECT_EQ(log, (std::vector<std::string>{"a", "b"}));
}

TEST(BehaviourTree, FallbackAndRetry) {
  std::vector<std::string> log;
  bt::Fallback f("f", bt::children(scripted("a", {F}, log), scripted("b", {S}, log)));
  EXPECT_EQ(f.tick(), S);
  log.clear();
  bt::Retry twice("r", 2, scripted("c", {F, S}, log)), once("r", 1, scripted("d", {F, S}, log));
  EXPECT_EQ(twice.tick(), S);
  EXPECT_EQ(once.tick(), F);
  EXPECT_EQ(log, (std::vector<std::string>{"c", "c", "d"}));
}

TEST(BehaviourTree, GuardStopsTheRunningAction) {
  std::vector<std::string> log;
  bool ok = true;
  std::string reason;
  bt::Guard g(
      "g", [&] { return ok; }, "lost", scripted("a", {R}, log),
      [&](const std::string&, Status, const std::string& r) { reason = r; });
  EXPECT_EQ(g.tick(), R);
  ok = false;
  EXPECT_EQ(g.tick(), F);
  EXPECT_EQ(log, (std::vector<std::string>{"a", "stop a"}));
  EXPECT_EQ(reason, "lost");
}

// ---------------------------------------------------------------- whole task
namespace {
struct Result {
  Status status;
  int in_place, collisions;
  double time;
  std::vector<Event> events;
};

Result run(Strategy strategy, const Faults& faults, unsigned seed) {
  const Cell cell = standard_cell();
  std::mt19937 rng(seed);
  Simulator robot(random_parts(rng), cell.home, faults, seed);
  robot.watch(cell.obstacles);
  Task task(robot, cell, strategy, seed);
  Status status = R;
  while (status == R && robot.now() < 600) {
    status = task.tick();
    robot.step(0.02);
  }
  int n = 0;
  for (const Part& p : robot.parts()) {
    const Vec3 d = p.position - cell.destination.at(p.id);
    n += std::hypot(d.x, d.y) < cell.tolerance + 0.005;
  }
  return {status, n, robot.collisions(), robot.now(), task.events()};
}
}  // namespace

TEST(Task, EveryStrategyWorksWithoutFaults) {
  for (const Strategy s : {Strategy::kScript, Strategy::kRestart, Strategy::kRecover})
    for (unsigned seed = 0; seed < 15; ++seed) {
      const Result r = run(s, {}, seed);
      EXPECT_EQ(r.status, S);
      EXPECT_EQ(r.in_place, 3);
      EXPECT_EQ(r.collisions, 0);
    }
}

TEST(Task, RecoversFromEachFaultAndNamesTheCause) {
  const std::vector<std::pair<Faults, std::string>> cases = {
      {{0.0015, 0.3, 0, 0, 0}, "gripper closed without the part"},
      {{0.0015, 0, 0.3, 0, 0}, "part not detected"},
      {{0.0015, 0, 0, 0.3, 0}, "part lost on the way"},
      {{0.0015, 0, 0, 0, 0.3}, "controller aborted the motion"}};
  for (const auto& [faults, reason] : cases) {
    int recovered = 0, named = 0, complete = 0;
    for (unsigned seed = 0; seed < 15; ++seed) {
      const Result r = run(Strategy::kRecover, faults, seed);
      const bool seen =
          std::any_of(r.events.begin(), r.events.end(), [&](const Event& e) { return e.reason == reason; });
      named += seen;
      complete += r.in_place == 3;
      recovered += seen && r.in_place == 3;
      EXPECT_EQ(r.collisions, 0);
    }
    EXPECT_GE(named, 6) << reason;  // a part reported 20 mm off is sometimes still gripped
    EXPECT_GE(recovered, 5) << reason;
    EXPECT_GE(complete, 9) << reason;
  }
}

TEST(Task, SameSeedGivesTheSameRun) {
  const Faults faults{0.0015, 0.1, 0.1, 0.1, 0.1};
  const Result a = run(Strategy::kRecover, faults, 7), b = run(Strategy::kRecover, faults, 7);
  EXPECT_EQ(a.time, b.time);
  EXPECT_EQ(a.events.size(), b.events.size());
}
