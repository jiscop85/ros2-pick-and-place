// Runs the task many times with random parts and faults. Prints one line of JSON per condition and strategy.
//   trials faults <number of runs>    ideal detections with injected faults
//   trials camera <number of runs>    parts found in simulated camera images, with a camera that is slightly misplaced
//   trials vision <number of scenes>  accuracy of the detection alone
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <thread>

#include "pick_place_core/perception.hpp"
#include "pick_place_core/simulator.hpp"
#include "pick_place_core/task.hpp"

using namespace pick_place;

namespace {

struct Condition {
  std::string name;
  Faults faults;
  bool camera{false};
  double shift{0}, turn{0};  // error of the camera calibration [m, rad]
};

struct Outcome {
  int in_place{0}, collisions{0};
  double time{0};
  bool reported{false};
  std::map<std::string, int> reasons;
};

/// Calls f(0) ... f(n - 1) on all processors.
template <typename F>
void parallel(int n, F f) {
  std::atomic<int> next{0};
  std::vector<std::thread> pool;
  for (unsigned k = 0; k < std::max(1U, std::thread::hardware_concurrency()); ++k)
    pool.emplace_back([&] {
      for (int i = next++; i < n; i = next++) f(i);
    });
  for (auto& t : pool) t.join();
}

Outcome run(const Condition& condition, Strategy strategy, int trial) {
  const Cell cell = standard_cell();
  std::mt19937 rng(1000 + trial);  // the same parts and the same camera error for every strategy
  Simulator robot(random_parts(rng), cell.home, condition.faults, 5000 + trial);
  robot.watch(cell.obstacles);
  if (condition.camera) {
    const Camera real = cell_camera(), believed = miscalibrated(real, condition.shift, condition.turn, rng);
    robot.use_detector([=](const Simulator& sim, std::mt19937& noise) {
      const RgbdImage image =
          render(real, cell_solids(cell, sim.parts(), sim.joints(), sim.gripper_width()), {}, noise);
      return find_parts(image, believed, Arm{}, sim.joints()).parts;
    });
  }
  Task task(robot, cell, strategy, 9000 + trial);
  bt::Status status = bt::Status::kRunning;
  while (status == bt::Status::kRunning && robot.now() < 600) {
    status = task.tick();
    robot.step(0.02);
  }
  Outcome out;
  for (const Part& part : robot.parts()) {  // judged by the true positions, not by what the task believes
    const Vec3 d = part.position - cell.destination.at(part.id);
    out.in_place += std::hypot(d.x, d.y) < cell.tolerance + 0.005;
  }
  out.collisions = robot.collisions();
  out.time = robot.now();
  out.reported = status == bt::Status::kSuccess;
  for (const Event& e : task.events())
    if (!e.ok) ++out.reasons[e.reason];
  return out;
}

void report(const std::vector<Condition>& conditions, int trials) {
  for (const Condition& condition : conditions)
    for (const Strategy strategy : {Strategy::kScript, Strategy::kRestart, Strategy::kRecover}) {
      std::vector<Outcome> all(static_cast<size_t>(trials));
      parallel(trials, [&](int i) { all[static_cast<size_t>(i)] = run(condition, strategy, i); });
      int complete = 0, in_place = 0, wrong = 0, collisions = 0;
      std::vector<double> times;
      std::map<std::string, int> reasons;
      for (const Outcome& o : all) {
        complete += o.in_place == 3;
        in_place += o.in_place;
        wrong += o.reported && o.in_place != 3;
        collisions += o.collisions;
        if (o.in_place == 3) times.push_back(o.time);
        for (const auto& [reason, count] : o.reasons) reasons[reason] += count;
      }
      std::sort(times.begin(), times.end());
      std::printf(
          "{\"condition\":\"%s\",\"strategy\":\"%s\",\"trials\":%d,\"complete\":%d,\"parts_in_place\":%d,"
          "\"wrong_success\":%d,\"collisions\":%d,\"median_time\":%.2f,\"failures\":{",
          condition.name.c_str(), to_string(strategy).c_str(), trials, complete, in_place, wrong, collisions,
          times.empty() ? 0.0 : times[times.size() / 2]);
      const char* comma = "";
      for (const auto& [reason, count] : reasons) std::printf("%s\"%s\":%d", comma, reason.c_str(), count), comma = ",";
      std::printf("}}\n");
      std::fflush(stdout);
    }
}

/// Random scenes with the arm at home: how exact is a detection, and how often is a part missed?
void vision(int scenes) {
  const Cell cell = standard_cell();
  const Camera camera = cell_camera();
  struct Error {
    double position, yaw, height, length, width;
  };
  std::vector<std::vector<Error>> found(static_cast<size_t>(scenes));
  parallel(scenes, [&](int i) {
    std::mt19937 rng(200000 + i);  // not used while the method was developed
    const auto parts = random_parts(rng);
    const auto seen =
        find_parts(render(camera, cell_solids(cell, parts, cell.home, kGripperOpen), {}, rng), camera, {}, cell.home);
    for (const Part& e : seen.parts)
      for (const Part& p : parts) {
        if (p.id != e.id) continue;
        double yaw = std::abs(std::remainder(e.yaw - p.yaw, kPi)), length = e.half.x - p.half.x,
               width = e.half.y - p.half.y;
        if (yaw > kPi / 4) {  // almost square: length and width are exchanged, which describes the same box
          yaw = kPi / 2 - yaw;
          length = e.half.x - p.half.y, width = e.half.y - p.half.x;
        }
        found[static_cast<size_t>(i)].push_back({std::hypot(e.position.x - p.position.x, e.position.y - p.position.y),
                                                 yaw, 2 * std::abs(e.half.z - p.half.z), 2 * std::abs(length),
                                                 2 * std::abs(width)});
      }
  });
  std::vector<double> v[5];
  for (const auto& scene : found)
    for (const Error& e : scene) {
      const double values[] = {1e3 * e.position, e.yaw * 180 / kPi, 1e3 * e.height, 1e3 * e.length, 1e3 * e.width};
      for (int k = 0; k < 5; ++k) v[k].push_back(values[k]);
    }
  std::printf("{\"scenes\":%d,\"parts\":%d,\"found\":%zu", scenes, 3 * scenes, v[0].size());
  const char* names[] = {"position_mm", "angle_deg", "height_mm", "length_mm", "width_mm"};
  for (int k = 0; k < 5; ++k) {
    std::sort(v[k].begin(), v[k].end());
    auto q = [&](double share) { return v[k][static_cast<size_t>(share * static_cast<double>(v[k].size() - 1))]; };
    std::printf(",\"%s\":{\"median\":%.3f,\"p95\":%.3f,\"max\":%.3f}", names[k], q(0.5), q(0.95), q(1));
  }
  std::printf("}\n");
}

}  // namespace

int main(int argc, char** argv) {
  const std::string job = argc > 1 ? argv[1] : "faults";
  const int n = argc > 2 ? std::atoi(argv[2]) : 1000;
  if (n < 1 || (job != "faults" && job != "camera" && job != "vision")) {
    std::fprintf(stderr, "usage: trials faults|camera|vision [number]\n");
    return 2;
  }
  constexpr double kNoise = 0.0015, kDegree = kPi / 180;
  if (job == "faults")
    report({{"no faults", {}},
            {"wrong detection 10 %", {kNoise, 0.10, 0, 0, 0}},
            {"missed detection 10 %", {kNoise, 0, 0.10, 0, 0}},
            {"slipping part 10 %", {kNoise, 0, 0, 0.10, 0}},
            {"aborted motion 10 %", {kNoise, 0, 0, 0, 0.10}},
            {"all of them 5 %", {kNoise, 0.05, 0.05, 0.05, 0.05}},
            {"all of them 10 %", {kNoise, 0.10, 0.10, 0.10, 0.10}}},
           n);
  if (job == "camera")
    report({{"camera, exact calibration", {}, true, 0, 0},
            {"calibration 2 mm, 0.1°", {}, true, 0.002, 0.1 * kDegree},
            {"calibration 5 mm, 0.3°", {}, true, 0.005, 0.3 * kDegree},
            {"calibration 10 mm, 0.6°", {}, true, 0.010, 0.6 * kDegree},
            {"2 mm, 0.1°, slip and abort 5 %", {kNoise, 0, 0, 0.05, 0.05}, true, 0.002, 0.1 * kDegree}},
           n);
  if (job == "vision") vision(n);
}
