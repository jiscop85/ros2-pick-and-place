#include <gtest/gtest.h>

#include <algorithm>

#include "pick_place_core/perception.hpp"
#include "pick_place_core/simulator.hpp"

using namespace pick_place;

namespace {
const CameraNoise kPerfect{0, 0, 0, 0};

const Part* by_id(const std::vector<Part>& parts, int id) {
  const auto it = std::find_if(parts.begin(), parts.end(), [&](const Part& p) { return p.id == id; });
  return it == parts.end() ? nullptr : &*it;
}

size_t pixel_of(const Camera& c, const Vec3& p) {
  const Vec3 q = c.pose.r.transpose() * (p - c.pose.p);
  return static_cast<size_t>(std::lround(c.cy + c.fy * q.y / q.z)) * static_cast<size_t>(c.width) +
         static_cast<size_t>(std::lround(c.cx + c.fx * q.x / q.z));
}
}  // namespace

// ---------------------------------------------------------------- camera
TEST(Camera, LooksAtItsTargetWithTheHorizonLevel) {
  const Vec3 eye{1.1, -0.2, 0.9}, target{0.4, 0.1, 0};
  const Pose p = looking_at(eye, target);
  EXPECT_LT(angle_between(p.r * p.r.transpose(), {}), 1e-9);
  EXPECT_LT((p.r.column(2) * (target - eye).norm() - (target - eye)).norm(), 1e-12);
  EXPECT_NEAR(p.r.column(0).z, 0, 1e-12);
  EXPECT_LT(p.r.column(1).z, 0);  // image y points down
}

TEST(Camera, DepthOfTheTableIsExact) {
  const Camera c = cell_camera();
  std::mt19937 rng(1);
  const Cell cell = standard_cell();
  const RgbdImage image = render(c, {{cell.obstacles[0], {0.2, 0.2, 0.2}}}, kPerfect, rng);
  int checked = 0;
  for (int y = 0; y < c.height; y += 7)
    for (int x = 0; x < c.width; x += 7) {
      const double z = image.depth[static_cast<size_t>(y) * 640 + static_cast<size_t>(x)];
      if (z == 0) continue;
      const Vec3 p = c.pose.r * (c.ray(x, y) * z) + c.pose.p;
      if (p.x > 1.09) continue;  // the front edge of the table
      EXPECT_NEAR(p.z, 0, 1e-6);
      ++checked;
    }
  EXPECT_GT(checked, 3000);
}

TEST(Camera, CloserThingsHideWhatIsBehindInEitherOrder) {
  const Camera c = cell_camera();
  const Vec3 far{0.45, 0.2, 0.02}, near = far + (c.pose.p - far) * 0.3;
  std::vector<Solid> solids{{Box{{far, {}}, {0.03, 0.03, 0.02}}, {1, 0, 0}}, {Capsule{near, near, 0.03}, {0, 1, 0}}};
  for (int order = 0; order < 2; ++order) {
    std::mt19937 rng(1);
    const RgbdImage image = render(c, solids, kPerfect, rng);
    const size_t i = pixel_of(c, near);
    EXPECT_GT(image.rgb[3 * i + 1], 50);
    EXPECT_EQ(image.rgb[3 * i], 0);
    const double centre = (c.pose.r.transpose() * (near - c.pose.p)).z;  // the sphere's surface is 3 cm closer
    EXPECT_LT(image.depth[i], centre - 0.02);
    std::swap(solids[0], solids[1]);
  }
}

// ---------------------------------------------------------------- detection
TEST(Perception, FindsEveryPartExactlyEnoughToGraspIt) {
  const Cell cell = standard_cell();
  const Camera camera = cell_camera();
  for (unsigned seed = 0; seed < 40; ++seed) {
    std::mt19937 rng(seed);
    const auto parts = random_parts(rng);
    const auto found =
        find_parts(render(camera, cell_solids(cell, parts, cell.home, kGripperOpen), {}, rng), camera, {}, cell.home);
    ASSERT_EQ(found.parts.size(), 3U) << "seed " << seed;
    for (const Part& p : parts) {
      const Part* e = by_id(found.parts, p.id);
      ASSERT_TRUE(e);
      EXPECT_LT(std::hypot(e->position.x - p.position.x, e->position.y - p.position.y), 0.003);
      const double yaw = std::abs(std::remainder(e->yaw - p.yaw, kPi / 2));  // a quarter turn if almost square
      EXPECT_LT(yaw, 0.14);
      EXPECT_NEAR(e->half.z, p.half.z, 0.001);
    }
  }
}

TEST(Perception, EmptyTableHasNoParts) {
  Cell cell = standard_cell();
  const Camera camera = cell_camera();
  std::mt19937 rng(1);  // the coloured places must not be taken for parts
  const auto found =
      find_parts(render(camera, cell_solids(cell, {}, cell.home, kGripperOpen), {}, rng), camera, {}, cell.home);
  EXPECT_TRUE(found.parts.empty());
}

TEST(Perception, PartlyHiddenPartIsRefusedAndNotGuessed) {
  const Camera camera = cell_camera();
  const Part part{1, {0.45, -0.25, 0.025}, 0.3, {0.03, 0.02, 0.025}};
  int refused = 0, seen = 0, wrong = 0;
  for (int i = -12; i <= 12; ++i) {  // a sphere between camera and part moves across the view
    const Vec3 between = part.position + (camera.pose.p - part.position) * 0.4 + Vec3{0, i * 0.005, 0};
    std::mt19937 rng(static_cast<unsigned>(i + 100));
    const std::vector<Solid> solids{{standard_cell().obstacles[0], {0.2, 0.24, 0.29}},
                                    {part.box(), part_colour(1)},
                                    {Capsule{between, between, 0.02}, {0.5, 0.5, 0.5}}};
    const auto found = find_parts(render(camera, solids, {}, rng), camera, {}, standard_cell().home);
    if (const Part* e = by_id(found.parts, 1)) {
      ++seen;
      wrong += std::hypot(e->position.x - part.position.x, e->position.y - part.position.y) > 0.006;
    } else {
      ++refused;
    }
  }
  EXPECT_GT(refused, 4);
  EXPECT_GT(seen, 4);
  EXPECT_EQ(wrong, 0);
}

TEST(Perception, CalibrationErrorMovesTheResultByAsMuch) {
  const Cell cell = standard_cell();
  const Camera real = cell_camera();
  Camera believed = real;
  believed.pose.p.y += 0.01;
  std::mt19937 rng(5);
  const auto parts = random_parts(rng);
  const auto image = render(real, cell_solids(cell, parts, cell.home, kGripperOpen), {}, rng);
  const auto found = find_parts(image, believed, {}, cell.home);
  ASSERT_EQ(found.parts.size(), 3U);
  for (const Part& p : parts) EXPECT_NEAR(by_id(found.parts, p.id)->position.y - p.position.y, 0.01, 0.002);
}

// ---------------------------------------------------------------- the whole task with the camera
TEST(CameraTask, EveryPartReachesItsPlace) {
  const Cell cell = standard_cell();
  const Camera camera = cell_camera();
  for (const double fault : {0.0, 0.08})
    for (unsigned seed = 0; seed < 6; ++seed) {
      std::mt19937 rng(seed);
      Simulator robot(random_parts(rng), cell.home, {0, 0, 0, fault, fault}, seed);
      robot.watch(cell.obstacles);
      robot.use_detector([&](const Simulator& sim, std::mt19937& noise) {
        const auto solids = cell_solids(cell, sim.parts(), sim.joints(), sim.gripper_width());
        return find_parts(render(camera, solids, {}, noise), camera, {}, sim.joints()).parts;
      });
      Task task(robot, cell, Strategy::kRecover, seed);
      bt::Status status = bt::Status::kRunning;
      while (status == bt::Status::kRunning && robot.now() < 300) {
        status = task.tick();
        robot.step(0.02);
      }
      EXPECT_EQ(status, bt::Status::kSuccess) << "seed " << seed << ", faults " << fault;
      for (const Part& p : robot.parts()) {
        const Vec3 d = p.position - cell.destination.at(p.id);
        EXPECT_LT(std::hypot(d.x, d.y), cell.tolerance + 0.005);
      }
      EXPECT_EQ(robot.collisions(), 0);
    }
}

TEST(Simulator, GripperCentresAPartOnlyInTheClosingDirection) {
  const Arm arm;
  const Part part{1, {0.45, -0.25, 0.025}, 0, {0.03, 0.02, 0.025}};
  // the tool stands 6 mm off along the part and 8 mm off across it; the fingers close across it
  const auto q = arm.inverse(pointing_down({0.456, -0.242, 0.025}, kPi / 2), standard_cell().home);
  ASSERT_TRUE(q);
  Simulator robot({part}, *q, {0, 0, 0, 0, 0}, 1);
  robot.start_gripper(0);
  for (int i = 0; i < 100; ++i) robot.step(0.02);
  ASSERT_TRUE(robot.holding());
  EXPECT_NEAR(robot.parts()[0].position.x, 0.45, 1e-9);
  EXPECT_NEAR(robot.parts()[0].position.y, -0.242, 1e-9);
}
