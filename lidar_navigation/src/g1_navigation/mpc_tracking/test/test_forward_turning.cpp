#include "mpc_tracking/forward_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using g1_forward::Point;
using g1_forward::Tracker;
using g1_se2::Pose;
using g1_se2::pi;

namespace {
constexpr double dt = 0.01;

void require(bool condition, const std::string &message) {
  if (!condition) throw std::runtime_error(message);
}

void initialTurn(const std::string &name,
                 double path_angle, double expected_sign) {
  Tracker tracker;
  const Pose goal{2 * std::cos(path_angle), 2 * std::sin(path_angle), path_angle};
  require(tracker.setPath({{0, 0}, {goal.x, goal.y}}, goal, false), name + ": setPath");
  const auto command = tracker.step({0, 0, 0}, dt, 0);
  require(command.vx == 0 && command.mode == "aligning", name + ": must turn in place");
  require(expected_sign == 0 ? std::abs(command.yaw) > 0 : command.yaw * expected_sign > 0,
          name + ": wrong turn sign");
  require(std::abs(command.yaw) <= 2.4 * dt + 1e-9, name + ": yaw slew exceeded");
}

void wrapTurn(const std::string &name,
              double path_angle, double initial_yaw, double sign) {
  Tracker tracker;
  const Pose goal{2 * std::cos(path_angle), 2 * std::sin(path_angle), path_angle};
  require(tracker.setPath({{0, 0}, {goal.x, goal.y}}, goal, false), name + ": setPath");
  const auto command = tracker.step({0, 0, initial_yaw}, dt, 0);
  require(command.yaw * sign > 0, name + ": antipodal sign changed");
}

void firstProjection() {
  Tracker tracker;
  require(tracker.setPath({{0, 0}, {2, 0}, {4, 0}, {6, 0}}, {6, 0, 0}, false),
          "first projection setPath");
  const auto command = tracker.step({4, 0, 0}, dt, 0);
  require(command.progress >= 3.9 && command.progress <= 4.1,
          "first projection did not find the current path segment");
  require(!command.replan, "first projection falsely requested replan");
}

std::vector<Point> arcPath() {
  std::vector<Point> path;
  for (int i = 0; i <= 24; ++i) {
    const double a = -pi / 2 + (pi / 2) * i / 24;
    path.push_back({0.5 * std::cos(a), 0.5 + 0.5 * std::sin(a)});
  }
  return path;
}

std::vector<Point> sPath() {
  std::vector<Point> path;
  for (int i = 0; i <= 80; ++i) {
    const double x = 4.0 * i / 80;
    path.push_back({x, 0.25 * std::sin(pi * x / 2)});
  }
  return path;
}

struct Result {
  bool reached{false}, safe_abort{false};
  double overshoot{0}, length{0}, max_yaw{0}, max_delta{0}, min_vx{1e9};
  int steps{0};
  std::string last_reason;
};

Result run(const std::string &name,
           std::vector<Point> path, Pose pose, Pose goal,
           bool allow_safe_abort = false) {
  Tracker tracker;
  require(tracker.setPath(std::move(path), goal, false), name + ": setPath");
  Result result;
  double v = 0, w = 0, previous_yaw = 0;
  std::string previous_mode;
  // The response is deliberately simple and deterministic. It represents a
  // measured body twist with first-order lag, not a robot or actuator model.
  for (int i = 0; i < 6000; ++i) {
    const auto command = tracker.step(pose, dt, w);
    require(std::isfinite(command.vx) && std::isfinite(command.yaw), name + ": nonfinite command");
    require((command.vx == 0 || command.vx >= 0.6 - 1e-9) && command.vx <= 1.0 + 1e-9, name + ": speed bounds");
    require(std::abs(command.yaw) <= 0.8 + 1e-9, name + ": yaw bounds");
    if (previous_mode == "aligning" && command.mode == "tracking")
      require(std::abs(command.heading_error) <= 30 * pi / 180 + 1e-6,
              name + ": alignment exited outside configured angular tolerance");
    const double delta = std::abs(command.yaw - previous_yaw);
    require(delta <= 2.4 * dt + 1e-6 || command.replan,
            name + ": yaw slew bounds");
    result.max_delta = std::max(result.max_delta, delta);
    result.max_yaw = std::max(result.max_yaw, std::abs(command.yaw));
    result.min_vx = std::min(result.min_vx, command.vx);
    result.last_reason = command.reason;
    result.steps = i + 1;
    if (command.reason == "goal_reached") { result.reached = true; break; }
    if (command.replan) { result.safe_abort = command.vx == 0; break; }
    // Exact constant-twist SE(2) integration uses the measured, delayed twist.
    v += (command.vx - v) * (dt / 0.18);
    w += (command.yaw - w) * (dt / 0.12);
    const Pose next = g1_se2::advance(pose, v, 0, w, dt);
    result.length += g1_se2::distance(pose, next);
    pose = next;
    const double tangent = goal.yaw;
    const double beyond = (pose.x - goal.x) * std::cos(tangent) +
                          (pose.y - goal.y) * std::sin(tangent);
    result.overshoot = std::max(result.overshoot, beyond);
    previous_yaw = command.yaw;
    previous_mode = command.mode;
  }
  std::cout << name << " reach=" << result.reached
            << " abort=" << result.safe_abort
            << " overshoot=" << result.overshoot
            << " length=" << result.length
            << " max_yaw=" << result.max_yaw
            << " maxdelta=" << result.max_delta
            << " min_vx=" << result.min_vx
            << " steps=" << result.steps
            << " reason=" << result.last_reason << '\n';
  require(result.reached || (allow_safe_abort && result.safe_abort),
          name + ": neither reached nor safely aborted within 60 s");
  require(result.length < 12, name + ": excessive travel length");
  require(result.overshoot < 0.8, name + ": excessive terminal overshoot");
  return result;
}
}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(3);
    initialTurn("initial_left_90", pi / 2, +1);
    initialTurn("initial_180", pi, 0);
    initialTurn("initial_right_90", -pi / 2, -1);
    wrapTurn("wrap_positive", -pi + 0.15, pi - 0.15, +1);
    wrapTurn("wrap_negative", pi - 0.15, -pi + 0.15, -1);
    firstProjection();
    run("straight", {{0, 0}, {1, 0}, {2, 0}, {3, 0}}, {0, 0, 0}, {3, 0, 0});
    run("side_front", {{0, 0}, {0.8, 0.5}, {1.6, 1}}, {0, 0, 0},
        {1.6, 1, std::atan2(0.5, 0.8)});
    run("behind", {{0, 0}, {-1, 0}, {-2, 0}}, {0, 0, 0}, {-2, 0, pi});
    run("radius_0p5_arc", arcPath(), {0, 0, 0}, {0.5, 0.5, pi / 2});
    run("s_turn", sPath(), {0, 0, 0}, {4, 0, std::atan(0.25 * pi / 2)});
    // Starting beyond the endpoint must not produce an unbounded orbit.
    run("endpoint_behind", {{0, 0}, {1, 0}, {2, 0}}, {2.55, 0, 0},
        {2, 0, 0}, true);
  } catch (const std::exception &e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
