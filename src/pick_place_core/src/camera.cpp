#include "pick_place_core/camera.hpp"

#include <algorithm>
#include <limits>
#include <utility>

namespace pick_place {
namespace {

constexpr double kFar = std::numeric_limits<double>::infinity();

Vec3 unit(const Vec3& v) { return v * (1 / v.norm()); }
Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

struct Hit {
  double t{kFar};
  Vec3 normal;
};

/// Ray against box, by the three pairs of parallel planes.
Hit cast(const Box& box, const Vec3& origin, const Vec3& ray) {
  const Mat3 to_box = box.pose.r.transpose();
  const Vec3 o = to_box * (origin - box.pose.p), d = to_box * ray;
  const double os[] = {o.x, o.y, o.z}, ds[] = {d.x, d.y, d.z}, h[] = {box.half.x, box.half.y, box.half.z};
  double enter = 0, leave = kFar;
  int axis = -1;
  for (int i = 0; i < 3; ++i) {
    if (std::abs(ds[i]) < 1e-12) {
      if (std::abs(os[i]) > h[i]) return {};
      continue;
    }
    const double a = (-h[i] - os[i]) / ds[i], b = (h[i] - os[i]) / ds[i];
    if (std::min(a, b) > enter) enter = std::min(a, b), axis = i;
    leave = std::min(leave, std::max(a, b));
  }
  if (axis < 0 || enter > leave) return {};
  return {enter, box.pose.r.column(axis) * (ds[axis] > 0 ? -1.0 : 1.0)};
}

/// Ray against capsule: the cylinder first, then the two spheres.
Hit cast(const Capsule& c, const Vec3& origin, const Vec3& ray) {
  Hit best;
  const Vec3 axis = c.b - c.a, m = origin - c.a;
  const double length2 = axis.dot(axis), r2 = c.radius * c.radius;
  auto solve = [](double a, double b, double q) {  // smaller root of a t^2 + 2 b t + q
    const double disc = b * b - a * q;
    return disc < 0 || a < 1e-12 ? kFar : (-b - std::sqrt(disc)) / a;
  };
  if (length2 > 1e-12) {
    const Vec3 d = ray - axis * (ray.dot(axis) / length2), o = m - axis * (m.dot(axis) / length2);
    const double t = solve(d.dot(d), d.dot(o), o.dot(o) - r2);
    if (t > 0 && t < kFar) {
      const double along = (m + ray * t).dot(axis) / length2;
      if (along >= 0 && along <= 1) best = {t, (m + ray * t - axis * along) * (1 / c.radius)};
    }
  }
  for (const Vec3& centre : {c.a, c.b}) {
    const Vec3 o = origin - centre;
    const double t = solve(ray.dot(ray), ray.dot(o), o.dot(o) - r2);
    if (t > 0 && t < best.t) best = {t, (o + ray * t) * (1 / c.radius)};
  }
  return best;
}

/// Centre and radius of a sphere around the shape.
std::pair<Vec3, double> bounds(const Box& b) { return {b.pose.p, b.half.norm()}; }
std::pair<Vec3, double> bounds(const Capsule& c) { return {(c.a + c.b) * 0.5, (c.b - c.a).norm() / 2 + c.radius}; }

}  // namespace

Pose looking_at(const Vec3& eye, const Vec3& target) {
  const Vec3 z = unit(target - eye), x = unit(cross(z, {0, 0, 1})), y = cross(z, x);
  return {eye, {{x.x, y.x, z.x, x.y, y.y, z.y, x.z, y.z, z.z}}};
}

Camera cell_camera() {
  Camera camera;
  camera.pose = looking_at({1.15, 0.0, 0.95}, {0.46, 0.0, 0.0});
  return camera;
}

Camera miscalibrated(const Camera& camera, double position, double angle, std::mt19937& rng) {
  std::normal_distribution<double> n;
  const Vec3 shift = unit({n(rng), n(rng), n(rng)}), axis = unit({n(rng), n(rng), n(rng)});
  Camera out = camera;
  out.pose.p = out.pose.p + shift * position;
  out.pose.r = rot_z(axis.z * angle) * rot_y(axis.y * angle) * rot_x(axis.x * angle) * out.pose.r;  // small angles
  return out;
}

Vec3 part_colour(int id) {
  switch (id) {
    case 1:
      return {0.95, 0.55, 0.15};
    case 2:
      return {0.20, 0.70, 0.75};
    default:
      return {0.85, 0.35, 0.40};
  }
}

std::vector<Solid> cell_solids(const Cell& cell, const std::vector<Part>& parts, const Joints& q, double width) {
  const Vec3 light{0.82, 0.85, 0.88}, dark{0.13, 0.35, 0.50}, steel{0.45, 0.50, 0.55};
  std::vector<Solid> out;
  for (size_t i = 0; i < cell.obstacles.size(); ++i)
    out.push_back({cell.obstacles[i], i == 0 ? Vec3{0.20, 0.24, 0.29} : Vec3{0.42, 0.47, 0.53}});
  for (const auto& [id, p] : cell.destination)
    out.push_back({Box{{{p.x, p.y, 0.001}, {}}, {0.045, 0.045, 0.0035}}, part_colour(id) * 0.45});
  const Arm arm;
  const auto links = arm.shape(q);
  for (size_t i = 0; i < links.size(); ++i) out.push_back({links[i], i % 2 == 0 ? dark : light});
  const Pose tool = arm.forward(q);
  auto attach = [&](const Vec3& p, const Vec3& half) { out.push_back({Box{tool * Pose{p, {}}, half}, steel}); };
  attach({0, 0, -0.05}, {0.055, 0.016, 0.012});
  for (const double side : {-1.0, 1.0}) attach({side * (width / 2 + 0.005), 0, -0.018}, {0.005, 0.011, 0.03});
  for (const Part& p : parts) out.push_back({p.box(), part_colour(p.id)});
  return out;
}

RgbdImage render(const Camera& camera, const std::vector<Solid>& solids, const CameraNoise& noise, std::mt19937& rng) {
  RgbdImage image{camera.width, camera.height, {}, {}};
  const size_t n = static_cast<size_t>(camera.width) * static_cast<size_t>(camera.height);
  image.rgb.resize(3 * n);
  image.depth.resize(n);
  std::uniform_real_distribution<double> uniform;
  std::normal_distribution<double> normal;
  const double brightness = 1 + noise.light_spread * (2 * uniform(rng) - 1);
  const Vec3 sun = unit({0.4 + 0.3 * uniform(rng), -0.5 + uniform(rng), 1.3});
  const Mat3 to_camera = camera.pose.r.transpose();
  // Every solid is cast only inside the image rectangle of its bounding sphere.
  std::vector<Hit> hits(n);
  std::vector<const Solid*> seen(n, nullptr);
  std::vector<Vec3> rays(n);
  for (size_t i = 0; i < n; ++i)
    rays[i] = camera.pose.r * camera.ray(static_cast<int>(i) % camera.width, static_cast<int>(i) / camera.width);
  for (const Solid& s : solids) {
    const auto [centre, radius] = std::visit([](const auto& shape) { return bounds(shape); }, s.shape);
    const Vec3 c = to_camera * (centre - camera.pose.p);
    int x0 = 0, y0 = 0, x1 = camera.width - 1, y1 = camera.height - 1;
    if (const double z = c.z - radius; z > 0.05) {
      x0 = std::max(x0, static_cast<int>(camera.cx + camera.fx * std::min((c.x - radius) / z, (c.x - radius) / c.z)));
      x1 = std::min(x1,
                    static_cast<int>(camera.cx + camera.fx * std::max((c.x + radius) / z, (c.x + radius) / c.z)) + 1);
      y0 = std::max(y0, static_cast<int>(camera.cy + camera.fy * std::min((c.y - radius) / z, (c.y - radius) / c.z)));
      y1 = std::min(y1,
                    static_cast<int>(camera.cy + camera.fy * std::max((c.y + radius) / z, (c.y + radius) / c.z)) + 1);
    }
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x) {
        const size_t i = static_cast<size_t>(y) * static_cast<size_t>(camera.width) + static_cast<size_t>(x);
        const Hit h = std::visit([&](const auto& shape) { return cast(shape, camera.pose.p, rays[i]); }, s.shape);
        if (h.t < hits[i].t) hits[i] = h, seen[i] = &s;
      }
  }
  size_t i = 0;
  for (int y = 0; y < camera.height; ++y) {
    for (int x = 0; x < camera.width; ++x, ++i) {
      const Hit& hit = hits[i];
      Vec3 colour{0.10, 0.12, 0.15};
      double depth = 0;
      if (seen[i]) {
        colour = seen[i]->colour * (0.45 + 0.55 * std::max(0.0, hit.normal.dot(sun)));
        depth = hit.t;  // the ray has depth 1, so t is the depth
        // steep surfaces return weaker light and are measured less exactly
        const double cosine = std::max(0.15, std::abs((to_camera * hit.normal).dot(unit(camera.ray(x, y)))));
        const double sigma = 0.0012 + 0.0019 * (depth - 0.4) * (depth - 0.4);
        depth += noise.depth_scale * sigma * std::min(2.0, 0.7 / cosine) * normal(rng);
        if (uniform(rng) < noise.missing) depth = 0;
      }
      image.depth[i] = static_cast<float>(depth);
      const double c[] = {colour.x, colour.y, colour.z};
      for (int k = 0; k < 3; ++k)
        image.rgb[3 * i + k] =
            static_cast<uint8_t>(255 * std::clamp(brightness * c[k] + noise.colour * normal(rng), 0.0, 1.0) + 0.5);
    }
  }
  return image;
}

}  // namespace pick_place
