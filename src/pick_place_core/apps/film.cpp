// Renders one run of the task with the camera by sphere tracing the same shapes that the collision check uses. After
// every picture comes the picture of the robot's own camera, 640 x 480.
//   film <seed> <fault probability> <width> <height> <seconds per frame>   > frames.rgb   2> captions.txt
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "pick_place_core/perception.hpp"
#include "pick_place_core/simulator.hpp"
#include "pick_place_core/task.hpp"

using namespace pick_place;

namespace {

struct Shape {
  bool is_box;
  Box box;
  Capsule capsule;
  Vec3 colour;
  double rounding{0};
};

double gap(const Shape& s, const Vec3& p) {
  if (s.is_box) return distance(p, s.box) - s.rounding;
  const Vec3 d = s.capsule.b - s.capsule.a;
  const double t = std::clamp((p - s.capsule.a).dot(d) / std::max(d.dot(d), 1e-12), 0.0, 1.0);
  return (p - s.capsule.a - d * t).norm() - s.capsule.radius;
}

struct Hit {
  double distance;
  const Shape* shape;
};

Hit nearest(const std::vector<Shape>& scene, const Vec3& p) {
  Hit h{1e9, nullptr};
  for (const Shape& s : scene)
    if (const double d = gap(s, p); d < h.distance) h = {d, &s};
  return h;
}

Shape box(const Box& b, const Vec3& colour, double r = 0.003) {
  Box inner = b;
  inner.half = {b.half.x - r, b.half.y - r, b.half.z - r};
  return {true, inner, {}, colour, r};
}

std::vector<Shape> shapes(const Simulator& sim, const Cell& cell) {
  const Vec3 light{0.82, 0.85, 0.88}, dark{0.13, 0.35, 0.50}, steel{0.45, 0.50, 0.55};
  const Vec3 part_colour[] = {{0.95, 0.55, 0.15}, {0.20, 0.70, 0.75}, {0.85, 0.35, 0.40}};
  std::vector<Shape> out;
  out.push_back(box(cell.obstacles[0], {0.20, 0.24, 0.29}));
  out.push_back(box(cell.obstacles[1], {0.42, 0.47, 0.53}));
  for (const auto& [id, p] : cell.destination)
    out.push_back(box({{{p.x, p.y, 0.001}, {}}, {0.045, 0.045, 0.0035}}, part_colour[id - 1] * 0.45));
  const Arm arm;
  const Joints q = sim.joints();
  const auto links = arm.shape(q);
  const Vec3 colours[] = {dark, light, dark, light};
  for (size_t i = 0; i < links.size(); ++i) out.push_back({false, {}, links[i], colours[i], 0});
  const Pose tool = arm.forward(q);
  auto attach = [&](const Vec3& p, const Vec3& half) { out.push_back(box({tool * Pose{p, {}}, half}, steel)); };
  attach({0, 0, -0.05}, {0.055, 0.016, 0.012});
  for (const double side : {-1.0, 1.0})
    attach({side * (sim.gripper_width() / 2 + 0.005), 0, -0.018}, {0.005, 0.011, 0.03});
  for (const Part& p : sim.parts()) out.push_back(box(p.box(), part_colour[p.id - 1]));
  return out;
}

Vec3 unit(const Vec3& v) { return v * (1 / v.norm()); }
Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Vec3 trace(const std::vector<Shape>& scene, const Vec3& eye, const Vec3& ray) {
  const Vec3 background = Vec3{0.05, 0.08, 0.12} + Vec3{0.05, 0.07, 0.09} * std::max(0.0, 0.5 + ray.z);
  double t = 0.2;
  Hit h{};
  for (int i = 0; i < 120 && t < 6; ++i, t += h.distance)
    if (h = nearest(scene, eye + ray * t); h.distance < 6e-4) break;
  if (t >= 6 || h.distance > 2e-3) return background;
  const Vec3 p = eye + ray * t;
  constexpr double e = 5e-4;
  auto f = [&](const Vec3& x) { return gap(*h.shape, x); };
  const Vec3 n = unit({f(p + Vec3{e, 0, 0}) - f(p - Vec3{e, 0, 0}), f(p + Vec3{0, e, 0}) - f(p - Vec3{0, e, 0}),
                       f(p + Vec3{0, 0, e}) - f(p - Vec3{0, 0, e})});
  const Vec3 sun = unit({0.5, -0.45, 1.1});
  double lit = 1;  // soft shadow: how close the ray to the light passes other shapes
  for (double s = 0.01; s < 1.5 && lit > 0.02;) {
    const double d = nearest(scene, p + n * 0.002 + sun * s).distance;
    lit = std::min(lit, 14 * std::max(d, 0.0) / s);
    s += std::clamp(d, 0.008, 0.2);
  }
  const double near = std::clamp(nearest(scene, p + n * 0.05).distance / 0.05, 0.0, 1.0);  // darker in corners
  const double shine = std::pow(std::max(0.0, n.dot(unit(sun - ray))), 40) * 0.25 * lit;
  const double light = 0.85 * std::max(0.0, n.dot(sun)) * lit + (0.30 + 0.12 * n.z) * (0.4 + 0.6 * near);
  return h.shape->colour * light + Vec3{shine, shine, shine};
}

void render(const std::vector<Shape>& scene, int w, int h, std::vector<uint8_t>& image) {
  const Vec3 eye{1.50, -0.30, 1.05}, target{0.32, 0.0, 0.17};
  const Vec3 forward = unit(target - eye), right = unit(cross(forward, {0, 0, 1})), up = cross(right, forward);
  const unsigned threads = std::max(1U, std::thread::hardware_concurrency());
  std::vector<std::thread> pool;
  for (unsigned k = 0; k < threads; ++k)
    pool.emplace_back([&, k] {
      for (int y = static_cast<int>(k); y < h; y += static_cast<int>(threads))
        for (int x = 0; x < w; ++x) {
          Vec3 c;
          for (const double s : {0.25, 0.75}) {  // two samples against jagged edges
            const double u = (x + s - w / 2.0) / h, v = (h / 2.0 - y - (1 - s)) / h;
            c = c + trace(scene, eye, unit(forward + right * (u * 0.84) + up * (v * 0.84))) * 0.5;
          }
          const double rgb[] = {c.x, c.y, c.z};
          for (int i = 0; i < 3; ++i)
            image[3 * (y * w + x) + i] =
                static_cast<uint8_t>(255 * std::pow(std::clamp(rgb[i], 0.0, 1.0), 1 / 1.8) + 0.5);
        }
    });
  for (auto& t : pool) t.join();
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 6) return 2;
  const auto seed = static_cast<unsigned>(std::atoi(argv[1]));
  const double p = std::atof(argv[2]), frame = std::atof(argv[5]);
  const int w = std::atoi(argv[3]), h = std::atoi(argv[4]);
  const Cell cell = standard_cell();
  std::mt19937 rng(seed);
  Simulator sim(random_parts(rng), cell.home, {0, 0, 0, p, p}, seed);
  sim.watch(cell.obstacles);
  const Camera camera = cell_camera();
  std::vector<Part> found;
  int looks = 0;
  sim.use_detector([&](const Simulator& s, std::mt19937& noise) {
    const auto solids = cell_solids(cell, s.parts(), s.joints(), s.gripper_width());
    ++looks;
    return found = find_parts(render(camera, solids, {}, noise), camera, {}, s.joints()).parts;
  });
  Task task(sim, cell, Strategy::kRecover, seed);
  std::vector<uint8_t> image(static_cast<size_t>(3 * w * h));
  double next = 0;
  size_t told = 0;
  bt::Status status = bt::Status::kRunning;
  while (status == bt::Status::kRunning && sim.now() < 300) {
    status = task.tick();
    for (; told < task.events().size(); ++told) {
      const Event& e = task.events()[told];
      std::fprintf(stderr, "%.2f\t%s\t%s\t%s\n", e.time, e.step.c_str(), e.ok ? "ok" : "failed", e.reason.c_str());
    }
    if (sim.now() >= next) {
      if (w > 0) {
        render(shapes(sim, cell), w, h, image);
        std::fwrite(image.data(), 1, image.size(), stdout);
        const auto solids = cell_solids(cell, sim.parts(), sim.joints(), sim.gripper_width());
        std::mt19937 noise(static_cast<unsigned>(1000 * sim.now()));
        const auto view = pick_place::render(camera, solids, {0.02, 1, 0.02, 0}, noise).rgb;
        std::fwrite(view.data(), 1, view.size(), stdout);
        // corners of the parts found by the latest look, in pixels of the camera
        std::fprintf(stderr, "%.2f\tfound\t%d\t", sim.now(), looks);
        for (const Part& part : found) {
          std::fprintf(stderr, "%d", part.id);
          for (int c = 0; c < 8; ++c) {
            const Vec3 corner{c & 1 ? part.half.x : -part.half.x, c & 2 ? part.half.y : -part.half.y,
                              c & 4 ? part.half.z : -part.half.z};
            const Vec3 q = camera.pose.r.transpose() * (part.position + rot_z(part.yaw) * corner - camera.pose.p);
            std::fprintf(stderr, " %.1f %.1f", camera.cx + camera.fx * q.x / q.z, camera.cy + camera.fy * q.y / q.z);
          }
          std::fprintf(stderr, ";");
        }
        std::fprintf(stderr, "\n");
      }
      next += frame;
    }
    sim.step(0.02);
  }
  std::fprintf(stderr, "%.2f\tend\t%s\t%zu parts in place\n", sim.now(),
               status == bt::Status::kSuccess ? "ok" : "failed", task.placed().size());
}
