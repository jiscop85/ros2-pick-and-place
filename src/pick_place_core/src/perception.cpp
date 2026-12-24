#include "pick_place_core/perception.hpp"

#include <algorithm>
#include <cmath>

namespace pick_place {
namespace {

constexpr int kParts = 3;

struct Rectangle {
  double x, y, yaw, half_length, half_width;
};

/// Value below which the given share of the numbers lies.
double quantile(std::vector<double>& v, double share) {
  const auto k = static_cast<long>(share * static_cast<double>(v.size() - 1));
  std::nth_element(v.begin(), v.begin() + k, v.end());
  return v[static_cast<size_t>(k)];
}

/// Smallest rectangle around the points. The outermost 1 % on every side is cut off against noise and the size is
/// corrected for it, assuming evenly spread points.
Rectangle fit_rectangle(const std::vector<Vec3>& points) {
  constexpr double kCut = 0.01;
  std::vector<double> u(points.size()), v(points.size());
  double best_area = 1e9;
  Rectangle best{};
  auto test = [&](double angle) {
    const double c = std::cos(angle), s = std::sin(angle);
    for (size_t i = 0; i < points.size(); ++i) {
      u[i] = c * points[i].x + s * points[i].y;
      v[i] = -s * points[i].x + c * points[i].y;
    }
    const double u0 = quantile(u, kCut), u1 = quantile(u, 1 - kCut), v0 = quantile(v, kCut), v1 = quantile(v, 1 - kCut);
    if ((u1 - u0) * (v1 - v0) >= best_area) return;
    best_area = (u1 - u0) * (v1 - v0);
    const double a = (u0 + u1) / 2, b = (v0 + v1) / 2, scale = 0.5 / (1 - 2 * kCut);
    best = {c * a - s * b, s * a + c * b, angle, (u1 - u0) * scale, (v1 - v0) * scale};
  };
  for (int i = 0; i < 45; ++i) test(i * kPi / 90);
  const double rough = best.yaw;
  for (int i = -8; i <= 8; ++i) test(rough + i * kPi / 720);
  if (best.half_width > best.half_length) std::swap(best.half_width, best.half_length), best.yaw += kPi / 2;
  best.yaw = wrap(best.yaw);
  return best;
}

}  // namespace

Detection find_parts(const RgbdImage& image, const Camera& camera, const Arm& arm, const Joints& q,
                     const PerceptionOptions& options) {
  const int w = image.width, h = image.height;
  const auto n = static_cast<int>(image.depth.size());
  const auto links = arm.shape(q);
  const Pose tool = arm.forward(q);
  const Capsule gripper{tool.p + tool.r * Vec3{-0.05, 0, -0.045}, tool.p + tool.r * Vec3{0.05, 0, -0.045}, 0.03};
  auto chroma = [](const Vec3& c) { return c * (1 / std::max(c.x + c.y + c.z, 1e-6)); };

  // 1. For every pixel: its position in the base frame, and the part whose colour it has (0: none).
  std::vector<Vec3> point(static_cast<size_t>(n));
  std::vector<int> label(static_cast<size_t>(n), 0);
  for (int i = 0; i < n; ++i) {
    const double z = image.depth[i];
    if (z <= 0) continue;
    point[i] = camera.pose.r * (camera.ray(i % w, i / w) * z) + camera.pose.p;
    const Vec3& p = point[i];
    if (p.z < options.min_height || p.z > 0.12 || p.x < 0.1 || p.x > 0.95 || std::abs(p.y) > 0.7) continue;
    const Vec3 c = chroma({image.rgb[3 * i] / 255.0, image.rgb[3 * i + 1] / 255.0, image.rgb[3 * i + 2] / 255.0});
    double best = options.colour_tolerance;
    for (int id = 1; id <= kParts; ++id)
      if (const double d = (c - chroma(part_colour(id))).norm(); d < best) best = d, label[i] = id;
    if (label[i] == 0) continue;
    const Capsule here{p, p, options.arm_margin};
    if (distance(here, gripper) < 0 ||
        std::any_of(links.begin(), links.end(), [&](const Capsule& link) { return distance(here, link) < 0; }))
      label[i] = 0;
  }

  Detection out;
  for (int id = 1; id <= kParts; ++id) {
    // 2. The largest connected patch of this colour.
    std::vector<int> patch, queue;
    for (int seed = 0; seed < n; ++seed) {
      if (label[seed] != id) continue;
      queue.assign(1, seed);
      label[seed] = -id;
      for (size_t k = 0; k < queue.size(); ++k)
        for (int dy = -2; dy <= 2; ++dy)  // two pixels wide, to step over single pixels without depth
          for (int dx = -2; dx <= 2; ++dx) {
            const int x = queue[k] % w + dx, y = queue[k] / w + dy;
            if (x < 0 || y < 0 || x >= w || y >= h || label[y * w + x] != id) continue;
            label[y * w + x] = -id;
            queue.push_back(y * w + x);
          }
      if (queue.size() > patch.size()) patch.swap(queue);
    }
    if (patch.empty()) continue;

    // 3. Its flat top: start near the highest points and move to the middle of what lies close by.
    std::vector<double> heights;
    for (const int i : patch) heights.push_back(point[i].z);
    double top = quantile(heights, 0.9);
    for (int round = 0; round < 4; ++round) {
      std::vector<double> close;
      for (const int i : patch)
        if (std::abs(point[i].z - top) < 0.004) close.push_back(point[i].z);
      if (!close.empty()) top = quantile(close, 0.5);
    }
    std::vector<Vec3> face;
    double area = 0;
    int outline = 0, hidden = 0;
    for (const int i : patch) {
      // Depth noise also lifts points of the side faces to this height and moves them towards the camera. The mean over
      // the neighbours tells the two apart.
      double sum = 0;
      int count = 0;
      for (int dy = -2; dy <= 2; ++dy)
        for (int dx = -2; dx <= 2; ++dx) {
          const int x = i % w + dx, y = i / w + dy;
          if (x < 0 || y < 0 || x >= w || y >= h || label[y * w + x] != -id) continue;
          sum += point[y * w + x].z, ++count;
        }
      if (std::abs(sum / count - top) > 0.0022) continue;
      // Where the pixel's ray meets the plane of the top: exact, without the noise of this pixel's depth.
      const Vec3 ray = camera.pose.r * camera.ray(i % w, i / w);
      const double z = (top - camera.pose.p.z) / ray.z;
      face.push_back(camera.pose.p + ray * z);
      area += z * z / (camera.fx * camera.fy * std::abs(ray.z));
      for (const auto& [dx, dy] : {std::pair{4, 0}, {-4, 0}, {0, 4}, {0, -4}}) {
        const int x = i % w + dx, y = i / w + dy;
        if (x < 0 || y < 0 || x >= w || y >= h || label[y * w + x] == -id) continue;
        ++outline;
        const double other = image.depth[y * w + x];
        hidden += other > 0 && other < z - 0.02;
      }
    }
    if (static_cast<int>(face.size()) < options.min_pixels) {
      out.rejected[id] = "too few points";
      continue;
    }
    if (hidden > options.max_hidden * outline) {
      out.rejected[id] = "partly hidden";
      continue;
    }

    // 4. The rectangle of the top gives position, angle and size; the height gives the rest.
    const Rectangle r = fit_rectangle(face);
    if (area < options.min_fill * 4 * r.half_length * r.half_width) {
      out.rejected[id] = "top is not a rectangle";
      continue;
    }
    Part part;
    part.id = id;
    part.half = {r.half_length, r.half_width, top / 2};
    part.position = {r.x, r.y, top / 2};
    part.yaw = r.yaw;
    out.parts.push_back(part);
  }
  return out;
}

}  // namespace pick_place
