// Collision checking, RRT-Connect, straight tool movements and timing within the joint limits.
#pragma once

#include <cstdint>
#include <optional>
#include <random>
#include <vector>

#include "pick_place_core/arm.hpp"

namespace pick_place {

/// Everything the arm must not touch. A held object moves with the tool.
struct Scene {
  std::vector<Box> obstacles;
  std::optional<Box> held;  // pose relative to the tool
  double margin{0.01};
};

/// Smallest gap between the arm (with a held object) and the scene or itself.
double clearance(const Arm& arm, const Scene& scene, const Joints& q);
bool collision_free(const Arm& arm, const Scene& scene, const Joints& q);
/// Checks the straight joint-space line between two configurations.
bool path_free(const Arm& arm, const Scene& scene, const Joints& a, const Joints& b, double step = 0.03);

using Path = std::vector<Joints>;

struct PlannerOptions {
  int max_iterations{4000};
  double step{0.35};
  int shortcuts{120};
};

/// Collision-free path around obstacles (Kuffner and LaValle 2000), shortened by random shortcuts.
std::optional<Path> plan(const Arm& arm, const Scene& scene, const Joints& start, const Joints& goal, std::mt19937& rng,
                         const PlannerOptions& options = {});

/// Moves the tool on a straight line. Fails if the line leaves the workspace, jumps between arm configurations or
/// touches something.
std::optional<Path> plan_straight(const Arm& arm, const Scene& scene, const Joints& start, const Pose& goal,
                                  double step = 0.01);

struct TrajectoryPoint {
  double time{0};
  Joints position{}, velocity{};
};
using Trajectory = std::vector<TrajectoryPoint>;

/// Follows the path exactly: speeds up once, slows down once, and stops briefly only at corners.
Trajectory time_path(const Arm& arm, const Path& path, double speed = 1.0);
/// Position at a time, by cubic interpolation, as the ROS trajectory controller does it.
Joints sample(const Trajectory& trajectory, double time);

}  // namespace pick_place
