// Combine the moving-turn revision with Astra's existing tracker API contract.
#include "mpc_tracking/forward_tracker.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

using g1_forward::Config;
using g1_forward::Output;
using g1_forward::Point;
using g1_forward::Tracker;
using g1_se2::Pose;
using g1_se2::pi;

namespace {
constexpr double dt = 0.01;
constexpr double eps = 1e-8;

void require(bool value, const char *message) {
  if (!value) throw std::runtime_error(message);
}

std::vector<Point> line(double end) {return {{0, 0}, {end / 2, 0}, {end, 0}};}

void movingHandoffUsesAcceptedAngle() {
  Tracker tracker;
  require(tracker.setPath(line(6), {6, 0, 0}, false, false), "set no-yaw path");
  const auto aligning = tracker.step({0, 0, pi}, dt, 0);
  require(aligning.mode == "aligning" && aligning.vx == 0, "large error must align first");
  const auto moving = tracker.step({0, 0, 20 * pi / 180}, dt, 0.9);
  require(moving.mode == "tracking" && std::abs(moving.vx - 0.8) < eps,
          "accepted 20 degree error must resume the new moving-speed mapping");
  require(std::abs(moving.yaw - aligning.yaw) <= 2.4 * dt + eps,
          "moving handoff broke yaw command continuity");
}

void freshGoalCanPreserveMovingCommand() {
  Tracker tracker;
  require(tracker.setPath(line(6), {6, 0, 0}, false, false), "set first moving path");
  Output before;
  for (int i = 0; i < 20; ++i) before = tracker.step({0, 0, 20 * pi / 180}, dt, 0);
  require(before.mode == "tracking" && before.vx > 0 && before.yaw < -0.1,
          "failed to establish a moving yaw command");
  const double angle = 20 * pi / 180;
  const Pose goal{6 * std::cos(angle), 6 * std::sin(angle), angle};
  require(tracker.setPath({{0, 0}, {goal.x, goal.y}}, goal, false, false, true),
          "new goal with command preservation rejected");
  const auto after = tracker.step({0, 0, 0}, dt, 0);
  require(after.mode == "tracking" && after.vx > 0,
          "a fresh accepted moving goal unnecessarily stopped");
  require(std::abs(after.yaw - before.yaw) <= 2.4 * dt + eps,
          "fresh goal discarded the previous published yaw command");
  require(after.yaw < 0, "new goal silently reset yaw to zero instead of slewing");
}

void noYawAndExplicitYawRemainDifferent() {
  Tracker free_heading;
  require(free_heading.setPath(line(3), {3, 0, pi}, false, false), "set free-heading goal");
  auto done = free_heading.step({3, 0, 0}, dt, 0);
  require(done.terminal && done.reason == "goal_reached" && done.vx == 0 && done.yaw == 0,
          "omitted goal yaw forced terminal rotation");
  require(free_heading.setPath(line(3), {3, 0, pi}, true, false), "replace completed goal path");
  done = free_heading.step({0, 0, 0}, dt, 0);
  require(done.terminal && done.reason == "goal_reached", "same goal resurrected after completion");
  require(free_heading.setPath({{3, 0}, {5, 0}}, {5, 0, 0}, false, false, true), "set new goal after completion");
  const auto fresh = free_heading.step({3, 0, 0}, dt, 0);
  require(!fresh.terminal && fresh.mode == "tracking" && fresh.vx > 0,
          "new goal retained the previous terminal latch");

  Tracker aligned_heading;
  require(aligned_heading.setPath(line(3), {3, 0, pi / 2}, false, true), "set explicit-yaw goal");
  const auto turning = aligned_heading.step({3, 0, 0}, dt, 0);
  require(turning.terminal && turning.reason == "terminal_alignment" && turning.vx == 0 && turning.yaw > 0,
          "explicit terminal yaw no longer requires alignment");
}

void faultResetsThePreservedCommandBaseline() {
  Tracker tracker;
  require(tracker.setPath(line(6), {6, 0, 0}, false, false), "set path for fault recovery");
  Output before;
  for (int i = 0; i < 20; ++i) before = tracker.step({0, 0, 20 * pi / 180}, dt, 0);
  require(before.yaw < -0.1, "failed to establish old command for fault recovery");
  const auto invalid = tracker.step({0, 0, 0}, 0, 0);
  require(invalid.vx == 0 && invalid.yaw == 0 && invalid.reason == "invalid_dt",
          "invalid input did not explicitly stop");
  require(tracker.setPath({{0, 0}, {0, 4}}, {0, 4, pi / 2}, false, false, true), "replace after fault");
  const auto recovered = tracker.step({0, 0, 0}, dt, 0);
  require(recovered.mode == "aligning" && recovered.yaw > 0 && recovered.yaw <= 2.4 * dt + eps,
          "command preservation resurrected the pre-fault yaw baseline");
}
}  // namespace

int main() {
  try {
    movingHandoffUsesAcceptedAngle();
    freshGoalCanPreserveMovingCommand();
    noYawAndExplicitYawRemainDifferent();
    faultResetsThePreservedCommandBaseline();
    std::cout << "moving-turn and Astra tracker contracts passed\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
