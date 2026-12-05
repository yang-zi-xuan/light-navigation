#include "mpc_tracking/forward_tracker.hpp"

#include <cassert>
#include <cmath>
#include <limits>

namespace {
constexpr double kPi = 3.14159265358979323846;

void near(double a, double b) {
  assert(std::abs(a - b) < 1e-9);
}

double pivotDuration(double yaw) {
  const double peak = std::min(std::sqrt(std::abs(yaw) * g1_forward::kPivotYawAcceleration),
                               g1_forward::kPivotYawSpeed);
  return std::abs(yaw) / peak + peak / g1_forward::kPivotYawAcceleration;
}

void assertTurnThenWalk(const std::vector<g1_forward::Waypoint> &points, double yaw) {
  constexpr double model_step = 0.1;
  constexpr double interval = 0.01;
  g1_forward::Tracker tracker;
  assert(tracker.setPath(points, model_step));
  const double turn_duration = pivotDuration(yaw);
  double last_yaw_rate = 0.0;
  for (double time = 0.0; time < turn_duration; time += interval) {
    const auto command = tracker.sample(time);
    assert(!command.finished);
    near(command.vx, 0.0);
    near(command.vy, 0.0);
    near(command.progress, 0.0);
    assert(command.yaw_rate * yaw >= 0.0);
    assert(std::abs(command.yaw_rate) <= g1_forward::kPivotYawSpeed);
    assert(std::abs(command.yaw_rate - last_yaw_rate) <= g1_forward::kPivotYawAcceleration * interval + 1e-9);
    last_yaw_rate = command.yaw_rate;
  }
  const auto command = tracker.sample(turn_duration + 1e-9);
  near(command.reference_yaw, yaw);
  near(std::hypot(command.vx, command.vy), 1.2);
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
  near(command.yaw_rate, 0.0);
  near(command.progress, 1.2);
  near(command.reference_yaw, kPi / 2);
  command = tracker.sample(1.5);
  near(command.yaw_rate, 1.0);
  near(command.reference_yaw, kPi / 2 + 0.25);

  const double pivot_end = 1.0 + pivotDuration(kPi / 2);
  command = tracker.sample(pivot_end);
  near(command.vx, 0.0);
  near(command.vy, -1.2);
  near(command.yaw_rate, 0.0);

  assert(!tracker.sample(pivot_end + 0.999).finished);
  command = tracker.sample(pivot_end + 1.0);
  assert(command.finished);
  assert(command.vx == 0.0 && command.vy == 0.0 && command.yaw_rate == 0.0);
  near(command.progress, 2.4);
  near(command.reference_yaw, kPi);

  // Bad replacements leave the original path available.
  assert(!tracker.setPath({{1, 0, 0}, {std::numeric_limits<double>::infinity(), 0, 0}}, 0.5));
  assert(!tracker.setPath({{1, 0, 0}}, 0.0));
  near(tracker.sample(0.0).vx, 1.2);
  near(tracker.sample(pivot_end + 1.0).reference_yaw, kPi);

  // Small translation with no change in heading still uses ordinary timing.
  const double short_distance = 0.00012;
  const double short_time = short_distance / 1.2;
  assert(tracker.setPath({{short_distance, 0, 0}}, 0.5));
  command = tracker.sample(short_time / 2);
  near(std::hypot(command.vx, command.vy), 1.2);
  near(command.yaw_rate, 0.0);
  assert(tracker.sample(short_time).finished);

  // Equivalent orientations across the angle wrap take the short turn.
  assert(tracker.setPath({{1.2, 0, kPi - 0.1}, {1.2, 0, -kPi + 0.1}}, 0.2));
  command = tracker.sample(1.0 + pivotDuration(0.2) / 2);
  near(command.yaw_rate, std::sqrt(0.2 * g1_forward::kPivotYawAcceleration));
  near(std::abs(command.reference_yaw), kPi);
  assert(!command.finished && command.vx == 0.0 && command.vy == 0.0);

  // The two recorded LightNav paths used millimetre position changes while
  // specifying a large initial turn. Both should turn before translating.
  assertTurnThenWalk({{0.0002, -0.0036, -0.3144}, {0.0002, -0.0038, -0.6284},
                      {0.0013, -0.0050, -0.9400}, {0.0748, -0.1338, -1.0560}}, -0.9400);
  assertTurnThenWalk({{0.0008, 0.0038, 0.3159}, {0.0024, 0.0046, 0.6301},
                      {0.0035, 0.0059, 0.9425}, {0.0044, 0.0074, 1.2479},
                      {0.0072, 0.0110, 1.5404}, {-0.0077, 0.1589, 1.6685}}, 1.5404);

  assert(tracker.setPath({{0, 0, 0}}, 0.2));
  command = tracker.sample(0.1);
  assert(!command.finished && command.vx == 0.0 && command.vy == 0.0 && command.yaw_rate == 0.0);
  assert(tracker.sample(0.2).finished);
  tracker.clear();
  assert(!tracker.hasPath());
}
