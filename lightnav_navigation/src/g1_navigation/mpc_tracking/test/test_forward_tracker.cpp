#include "mpc_tracking/forward_tracker.hpp"

#include <cassert>
#include <cmath>
#include <limits>

namespace {
constexpr double kPi = 3.14159265358979323846;

void near(double a, double b) {
  assert(std::abs(a - b) < 1e-9);
}
}

int main() {
  g1_forward::Tracker tracker;
  assert(tracker.setPath({{1.2, 0, kPi / 2}, {1.2, 0, kPi}, {1.2, 1.2, kPi}}, 0.5));

  auto command = tracker.sample(0.0);
  near(command.vx, 1.2);
  near(command.vy, 0.0);
  near(command.yaw_rate, kPi / 2);

  // A simultaneous turn preserves both 1.2 m/s and the straight start-frame chord.
  command = tracker.sample(0.5);
  near(std::hypot(command.vx, command.vy), 1.2);
  near(command.vx, 1.2 * std::cos(kPi / 4));
  near(command.vy, -1.2 * std::sin(kPi / 4));
  near(command.reference_yaw, kPi / 4);
  near(command.progress, 0.6);

  command = tracker.sample(1.0);
  near(command.vx, 0.0);
  near(command.vy, 0.0);
  near(command.yaw_rate, kPi);
  near(command.progress, 1.2);
  command = tracker.sample(1.5);
  near(command.vx, 0.0);
  near(command.vy, -1.2);
  near(command.yaw_rate, 0.0);

  assert(!tracker.sample(2.499).finished);
  command = tracker.sample(2.5);
  assert(command.finished);
  assert(command.vx == 0.0 && command.vy == 0.0 && command.yaw_rate == 0.0);
  near(command.progress, 2.4);
  near(command.reference_yaw, kPi);

  // Bad replacements leave the original path available.
  assert(!tracker.setPath({{1, 0, 0}, {std::numeric_limits<double>::infinity(), 0, 0}}, 0.5));
  assert(!tracker.setPath({{1, 0, 0}}, 0.0));
  near(tracker.sample(0.0).vx, 1.2);
  near(tracker.sample(2.5).reference_yaw, kPi);

  const double short_distance = 0.00012;
  const double short_time = short_distance / 1.2;
  assert(tracker.setPath({{short_distance, 0, 0.1}}, 0.5));
  command = tracker.sample(short_time / 2);
  near(std::hypot(command.vx, command.vy), 1.2);
  near(command.yaw_rate, 0.1 / short_time);
  assert(tracker.sample(short_time).finished);

  // Equivalent orientations across the angle wrap take the short turn.
  assert(tracker.setPath({{0, 0, kPi - 0.1}, {0, 0, -kPi + 0.1}}, 0.2));
  command = tracker.sample(0.2);
  near(command.yaw_rate, 1.0);
  assert(!command.finished && command.vx == 0.0 && command.vy == 0.0);

  assert(tracker.setPath({{0, 0, 0}}, 0.2));
  command = tracker.sample(0.1);
  assert(!command.finished && command.vx == 0.0 && command.vy == 0.0 && command.yaw_rate == 0.0);
  assert(tracker.sample(0.2).finished);
  tracker.clear();
  assert(!tracker.hasPath());
}
