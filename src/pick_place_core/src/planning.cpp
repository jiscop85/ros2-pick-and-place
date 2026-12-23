#include "pick_place_core/planning.hpp"

#include <algorithm>
#include <limits>

namespace pick_place {

double clearance(const Arm& arm, const Scene& scene, const Joints& q) {
  const auto links = arm.shape(q);
  double d = std::min({distance(links[0], links[2]), distance(links[0], links[3]), distance(links[1], links[3])});
  for (const Box& box : scene.obstacles)
    for (size_t i = 1; i < links.size(); ++i) d = std::min(d, distance(links[i], box));
  if (scene.held) {  // the object as a capsule along its longest edge that contains the box
    const Pose p = arm.forward(q) * scene.held->pose;
    const Vec3 h = scene.held->half;
    const Vec3 axis = h.x >= h.y && h.x >= h.z ? Vec3{h.x, 0, 0} : h.y >= h.z ? Vec3{0, h.y, 0} : Vec3{0, 0, h.z};
    const Capsule object{p.p - p.r * axis, p.p + p.r * axis, (h - axis).norm()};
    for (const Box& box : scene.obstacles) d = std::min(d, distance(object, box));
    d = std::min({d, distance(object, links[0]), distance(object, links[1])});
  }
  return d;
}

bool collision_free(const Arm& arm, const Scene& scene, const Joints& q) {
  return arm.within_limits(q) && clearance(arm, scene, q) > scene.margin;
}

bool path_free(const Arm& arm, const Scene& scene, const Joints& a, const Joints& b, double step) {
  const int n = std::max(1, static_cast<int>(std::ceil(max_difference(a, b) / step)));
  for (int i = 0; i <= n; ++i)
    if (!collision_free(arm, scene, interpolate(a, b, static_cast<double>(i) / n))) return false;
  return true;
}

namespace {

struct Tree {
  std::vector<Joints> nodes;
  std::vector<int> parent;

  int nearest(const Joints& q) const {
    int best = 0;
    double best_d = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < nodes.size(); ++i) {
      double d = 0;
      for (int j = 0; j < kJoints; ++j) d += (nodes[i][j] - q[j]) * (nodes[i][j] - q[j]);
      if (d < best_d) best_d = d, best = static_cast<int>(i);
    }
    return best;
  }
  Path to_root(int i) const {
    Path p;
    for (; i >= 0; i = parent[i]) p.push_back(nodes[i]);
    return p;
  }
};

/// Grows the tree towards q, once or until something is in the way. Returns the new node, or -1.
int extend(const Arm& arm, const Scene& scene, Tree& tree, const Joints& q, double step, bool keep_going) {
  int from = tree.nearest(q), added = -1;
  while (true) {
    const double d = max_difference(tree.nodes[from], q);
    if (d < 1e-9) return from;
    const Joints next = d <= step ? q : interpolate(tree.nodes[from], q, step / d);
    if (!path_free(arm, scene, tree.nodes[from], next)) return added;
    tree.nodes.push_back(next);
    tree.parent.push_back(from);
    from = added = static_cast<int>(tree.nodes.size()) - 1;
    if (!keep_going || d <= step) return added;
  }
}

void shorten(const Arm& arm, const Scene& scene, Path& path, std::mt19937& rng, int attempts) {
  const Joints goal = path.back();
  for (int k = 0; k < attempts && path.size() > 2; ++k) {
    // two random points anywhere on the path, not only its corners
    std::uniform_real_distribution<double> along(0.0, static_cast<double>(path.size() - 1));
    double s = along(rng), t = along(rng);
    if (s > t) std::swap(s, t);
    const size_t i = static_cast<size_t>(s), j = static_cast<size_t>(t);
    if (i == j) continue;
    const Joints a = interpolate(path[i], path[i + 1], s - static_cast<double>(i));
    const Joints b = j + 1 < path.size() ? interpolate(path[j], path[j + 1], t - static_cast<double>(j)) : path[j];
    if (!path_free(arm, scene, a, b)) continue;
    Path shorter(path.begin(), path.begin() + static_cast<long>(i) + 1);
    shorter.push_back(a);
    shorter.push_back(b);
    shorter.insert(shorter.end(), path.begin() + static_cast<long>(j) + 1, path.end());
    path.clear();
    for (const Joints& q : shorter)
      if (path.empty() || max_difference(path.back(), q) > 1e-6) path.push_back(q);
    path.back() = goal;  // the loop above may have kept a neighbour of the exact goal
  }
}

}  // namespace

std::optional<Path> plan(const Arm& arm, const Scene& scene, const Joints& start, const Joints& goal, std::mt19937& rng,
                         const PlannerOptions& options) {
  if (!collision_free(arm, scene, start) || !collision_free(arm, scene, goal)) return std::nullopt;
  if (path_free(arm, scene, start, goal)) return Path{start, goal};
  Tree a{{start}, {-1}}, b{{goal}, {-1}};
  bool from_start = true;
  for (int k = 0; k < options.max_iterations; ++k) {
    Joints q;
    for (int j = 0; j < kJoints; ++j) q[j] = std::uniform_real_distribution<double>(arm.lower[j], arm.upper[j])(rng);
    const int added = extend(arm, scene, a, q, options.step, false);
    if (added >= 0) {
      const Joints reached = a.nodes[added];
      const int met = extend(arm, scene, b, reached, options.step, true);
      if (met >= 0 && max_difference(b.nodes[met], reached) < 1e-9) {
        Path first = a.to_root(added), second = b.to_root(met);
        std::reverse(first.begin(), first.end());
        first.insert(first.end(), second.begin() + 1, second.end());
        if (!from_start) std::reverse(first.begin(), first.end());
        shorten(arm, scene, first, rng, options.shortcuts);
        return first;
      }
    }
    std::swap(a, b);
    from_start = !from_start;
  }
  return std::nullopt;
}

std::optional<Path> plan_straight(const Arm& arm, const Scene& scene, const Joints& start, const Pose& goal,
                                  double step) {
  const Pose from = arm.forward(start);
  const double turn = angle_between(from.r, goal.r), length = (goal.p - from.p).norm();
  if (turn > 0.02) return std::nullopt;  // only for moves that keep the orientation
  const int n = std::max(1, static_cast<int>(std::ceil(length / step)));
  Path path{start};
  for (int i = 1; i <= n; ++i) {
    const double t = static_cast<double>(i) / n;
    const auto q = arm.inverse(Pose{from.p + (goal.p - from.p) * t, goal.r}, path.back());
    if (!q || max_difference(*q, path.back()) > 0.25 || !path_free(arm, scene, path.back(), *q)) return std::nullopt;
    path.push_back(*q);
  }
  return path;
}

Trajectory time_path(const Arm& arm, const Path& path, double speed) {
  Trajectory out{{0.0, path.front(), {}}};
  // Split at corners. Within a piece the direction is almost constant and one trapezoidal speed profile is used.
  size_t begin = 0;
  auto direction = [&](size_t i) {
    Joints d;
    const double n = std::max(max_difference(path[i], path[i + 1]), 1e-12);
    for (int j = 0; j < kJoints; ++j) d[j] = (path[i + 1][j] - path[i][j]) / n;
    return d;
  };
  while (begin + 1 < path.size()) {
    size_t end = begin + 1;
    while (end + 1 < path.size() && max_difference(direction(end - 1), direction(end)) < 0.15) ++end;
    // s runs from 0 to the piece's length, measured as the largest joint movement
    std::vector<double> s{0.0};
    double v = std::numeric_limits<double>::infinity(), a = v;
    for (size_t i = begin; i < end; ++i) {
      s.push_back(s.back() + max_difference(path[i], path[i + 1]));
      const Joints d = direction(i);
      for (int j = 0; j < kJoints; ++j) {
        if (std::abs(d[j]) < 1e-9) continue;
        v = std::min(v, 0.9 * speed * arm.max_velocity[j] / std::abs(d[j]));
        a = std::min(a, 0.6 * speed * arm.max_acceleration[j] / std::abs(d[j]));
      }
    }
    const double length = s.back();
    if (length > 1e-9) {
      v = std::min(v, std::sqrt(length * a));
      const double ramp = v / a, total = length / v + ramp, t0 = out.back().time;
      const int n = std::max(4, static_cast<int>(std::ceil(total / 0.02)));
      size_t i = 0;
      for (int k = 1; k <= n; ++k) {
        const double t = total * k / n, rest = total - t;
        const double x = t < ramp ? a * t * t / 2 : rest < ramp ? length - a * rest * rest / 2 : v * (t - ramp / 2);
        const double w = k == n ? 0 : std::min({a * t, a * rest, v});
        while (i + 2 < s.size() && x > s[i + 1]) ++i;
        TrajectoryPoint point{t0 + t, {}, {}};
        const double part = std::clamp((x - s[i]) / std::max(s[i + 1] - s[i], 1e-12), 0.0, 1.0);
        point.position = interpolate(path[begin + i], path[begin + i + 1], part);
        const Joints d = direction(begin + i);
        for (int j = 0; j < kJoints; ++j) point.velocity[j] = d[j] * w;
        out.push_back(point);
      }
    }
    begin = end;
  }
  out.back().position = path.back();
  return out;
}

Joints sample(const Trajectory& trajectory, double time) {
  if (time <= trajectory.front().time) return trajectory.front().position;
  if (time >= trajectory.back().time) return trajectory.back().position;
  const auto next = std::upper_bound(trajectory.begin(), trajectory.end(), time,
                                     [](double t, const TrajectoryPoint& p) { return t < p.time; });
  const TrajectoryPoint &p = *(next - 1), &q = *next;
  const double h = q.time - p.time, u = (time - p.time) / h, u2 = u * u, u3 = u2 * u;
  Joints out;
  for (int j = 0; j < kJoints; ++j)
    out[j] = (2 * u3 - 3 * u2 + 1) * p.position[j] + (u3 - 2 * u2 + u) * h * p.velocity[j] +
             (3 * u2 - 2 * u3) * q.position[j] + (u3 - u2) * h * q.velocity[j];
  return out;
}

}  // namespace pick_place
