// Runs the task many times with random parts and faults and writes one line of JSON per condition and strategy.
//   trials <number of trials>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <map>

#include "pick_place_core/simulator.hpp"
#include "pick_place_core/task.hpp"

using namespace pick_place;

int main(int argc, char** argv) {
  const int trials = argc > 1 ? std::atoi(argv[1]) : 1000;
  const std::vector<std::pair<const char*, Faults>> conditions = {
      {"no faults", {}},
      {"wrong detection 10 %", {0.0015, 0.10, 0, 0, 0}},
      {"missed detection 10 %", {0.0015, 0, 0.10, 0, 0}},
      {"slipping part 10 %", {0.0015, 0, 0, 0.10, 0}},
      {"aborted motion 10 %", {0.0015, 0, 0, 0, 0.10}},
      {"all of them 5 %", {0.0015, 0.05, 0.05, 0.05, 0.05}},
      {"all of them 10 %", {0.0015, 0.10, 0.10, 0.10, 0.10}}};
  const Cell cell = standard_cell();
  for (const auto& [name, faults] : conditions) {
    for (const Strategy strategy : {Strategy::kScript, Strategy::kRestart, Strategy::kRecover}) {
      int complete = 0, in_place = 0, believed_wrong = 0, collisions = 0;
      std::vector<double> times;
      std::map<std::string, int> reasons;
      for (int trial = 0; trial < trials; ++trial) {
        std::mt19937 rng(1000 + trial);  // the same parts for every strategy
        Simulator robot(random_parts(rng), cell.home, faults, 5000 + trial);
        robot.watch(cell.obstacles);
        Task task(robot, cell, strategy, 9000 + trial);
        bt::Status status = bt::Status::kRunning;
        while (status == bt::Status::kRunning && robot.now() < 600) {
          status = task.tick();
          robot.step(0.02);
        }
        int n = 0;  // judged by the true positions, not by what the task believes
        for (const Part& part : robot.parts()) {
          const Vec3 d = part.position - cell.destination.at(part.id);
          n += std::hypot(d.x, d.y) < cell.tolerance + 0.005;
        }
        in_place += n;
        complete += n == 3;
        believed_wrong += status == bt::Status::kSuccess && n != 3;
        collisions += robot.collisions();
        if (n == 3) times.push_back(robot.now());
        for (const Event& e : task.events())
          if (!e.ok) ++reasons[e.reason];
      }
      std::sort(times.begin(), times.end());
      std::printf(
          "{\"condition\":\"%s\",\"strategy\":\"%s\",\"trials\":%d,\"complete\":%d,\"parts_in_place\":%d,"
          "\"wrong_success\":%d,\"collisions\":%d,\"median_time\":%.2f,\"failures\":{",
          name, to_string(strategy).c_str(), trials, complete, in_place, believed_wrong, collisions,
          times.empty() ? 0.0 : times[times.size() / 2]);
      const char* comma = "";
      for (const auto& [reason, count] : reasons) std::printf("%s\"%s\":%d", comma, reason.c_str(), count), comma = ",";
      std::printf("}}\n");
      std::fflush(stdout);
    }
  }
}
