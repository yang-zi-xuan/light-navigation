#include "mpc_tracking/forward_tracker.hpp"

#include <cassert>
#include <cmath>
#include <limits>

namespace {
constexpr double kPi = 3.14159265358979323846;

void near(double a, double b) {
  assert(std::abs(a - b) < 1e-9);
}

void assertWalking(const g1_forward::Output &command, double bearing, double heading) {
  assert(!command.finished && !command.turning && !command.turn_completed);
  near(command.vx, 1.2 * std::cos(bearing - heading));
  near(command.vy, 1.2 * std::sin(bearing - heading));
  near(std::hypot(command.vx, command.vy), 1.2);
  near(command.yaw_rate, 0.0);
  near(command.reference_yaw, heading);
}

void assertTurnCompleted(const g1_forward::Output &command, double heading, double progress = 0.0) {
  assert(command.finished && !command.turning && command.turn_completed);
  near(command.vx, 0.0);
  near(command.vy, 0.0);
  near(command.yaw_rate, 0.0);
  near(command.reference_yaw, heading);
  near(command.progress, progress);
}

double pivotDuration(double yaw) {
  const double peak = std::min(std::sqrt(std::abs(yaw) * g1_forward::kPivotYawAcceleration),
                               g1_forward::kPivotYawSpeed);
  return std::abs(yaw) / peak + peak / g1_forward::kPivotYawAcceleration;
}

void assertTurnBoundary(const std::vector<g1_forward::Waypoint> &points, double yaw) {
  constexpr double model_step = 0.1;
  constexpr double interval = 0.01;
  g1_forward::Tracker tracker;
  assert(tracker.setPath(points, model_step));
  const double turn_duration = pivotDuration(yaw);
  double last_yaw_rate = 0.0;
  for (double time = 0.0; time < turn_duration; time += interval) {
    const auto command = tracker.sample(time);
    assert(!command.finished && command.turning && !command.turn_completed);
    near(command.vx, 0.0);
    near(command.vy, 0.0);
    near(command.progress, 0.0);
    assert(command.yaw_rate * yaw >= 0.0);
    assert(std::abs(command.yaw_rate) <= g1_forward::kPivotYawSpeed);
    assert(std::abs(command.yaw_rate - last_yaw_rate) <= g1_forward::kPivotYawAcceleration * interval + 1e-9);
    last_yaw_rate = command.yaw_rate;
  }
  assertTurnCompleted(tracker.sample(turn_duration + 1e-9), yaw);
  assertTurnCompleted(tracker.sample(turn_duration + 1.0), yaw);
}
}

int main() {
  g1_forward::Tracker tracker;
  // Both diagonal directions hold the body heading, including the 45° boundary.
  for (const double bearing : {kPi / 6, -kPi / 6, kPi / 4, -kPi / 4}) {
    const double x = 1.2 * std::cos(bearing);
    const double y = std::abs(bearing) == kPi / 4 ? std::copysign(x, bearing) : 1.2 * std::sin(bearing);
    assert(tracker.setPath({{x, y, kPi / 2}}, 0.1));
    assertWalking(tracker.sample(0.0), bearing, 0.0);
    assertWalking(tracker.sample(0.5), bearing, 0.0);
    near(tracker.sample(0.5).progress, 0.6);
    const auto done = tracker.sample(1.0 + 1e-9);
    assert(done.finished && !done.turn_completed);
    near(done.progress, 1.2);
  }

  // Bad replacements leave the original path available.
  assert(!tracker.setPath({{1, 0, 0}, {std::numeric_limits<double>::infinity(), 0, 0}}, 0.5));
  assert(!tracker.setPath({{1, 0, 0}}, 0.0));
  assertWalking(tracker.sample(0.0), -kPi / 4, 0.0);

  for (const double lateral : {1.01, -1.01}) {
    assertTurnBoundary({{1.0, lateral, 0.1}}, std::atan2(lateral, 1.0));
  }

  // A behind-the-body target requires a half turn before a fresh plan.
  assert(tracker.setPath({{-1.2, 0, 0}}, 0.1));
  const double reverse_duration = pivotDuration(kPi);
  auto command = tracker.sample(reverse_duration / 2);
  near(command.vx, 0.0);
  near(command.vy, 0.0);
  near(std::abs(command.yaw_rate), g1_forward::kPivotYawSpeed);
  assertTurnCompleted(tracker.sample(reverse_duration + 0.1), kPi);

  // A walk can lead into a protected turn. Subsequent movement needs a new plan.
  assert(tracker.setPath({{1.2, 0, 0}, {1.2, 1.2, 0}}, 0.1));
  const double turn_duration = pivotDuration(kPi / 2);
  assertWalking(tracker.sample(0.5), 0, 0);
  assert(tracker.sample(1.0 + turn_duration / 2).turning);
  assertTurnCompleted(tracker.sample(1.0 + turn_duration + 1.5), kPi / 2, 1.2);
  assert(tracker.setPath({{1.2, 1.2, 0}}, 0.1));
  assertWalking(tracker.sample(0.5), kPi / 4, 0);

  // Small translation with no change in heading still uses ordinary timing.
  const double short_distance = 0.00012;
  const double short_time = short_distance / 1.2;
  assert(tracker.setPath({{short_distance, 0, 0}}, 0.5));
  command = tracker.sample(short_time / 2);
  near(std::hypot(command.vx, command.vy), 1.2);
  near(command.yaw_rate, 0.0);
  assert(tracker.sample(short_time).finished);

  // Pure rotation crosses the wrap while continuing in the same direction.
  assert(tracker.setPath({{0, 0, kPi - 0.1}, {0, 0, -kPi + 0.1}}, 0.2));
  const double spin_duration = pivotDuration(kPi + 0.1);
  command = tracker.sample(spin_duration / 2);
  near(command.yaw_rate, g1_forward::kPivotYawSpeed);
  near(command.vx, 0.0);
  near(command.vy, 0.0);
  assertTurnCompleted(tracker.sample(spin_duration + 1e-9), -kPi + 0.1);

  // An in-range destination walks diagonally even when the model prefixes a turn.
  assert(tracker.setPath({{0, 0, 0.4}, {0.001, 0.002, 0.8}, {1.2, 0.6, 0.9}}, 0.1));
  assertWalking(tracker.sample(0.0), std::atan2(0.6, 1.2), 0.0);
  assert(tracker.setPath({{0, 0, 0.4}, {0, 0.001, 0.4}, {1.2, 0.6, 0.4}}, 0.1));
  assertWalking(tracker.sample(0.0), std::atan2(0.6, 1.2), 0.0);

  // The two recorded LightNav paths used millimetre position changes while
  // specifying a large initial turn. Their displacement bearings exceed 45°.
  assertTurnBoundary({{0.0002, -0.0036, -0.3144}, {0.0002, -0.0038, -0.6284},
                      {0.0013, -0.0050, -0.9400}, {0.0748, -0.1338, -1.0560}},
                     std::atan2(-0.1338, 0.0748));
  assertTurnBoundary({{0.0008, 0.0038, 0.3159}, {0.0024, 0.0046, 0.6301},
                      {0.0035, 0.0059, 0.9425}, {0.0044, 0.0074, 1.2479},
                      {0.0072, 0.0110, 1.5404}, {-0.0077, 0.1589, 1.6685}},
                     std::atan2(0.1589, -0.0077));

  // A final stationary heading remains a separate rotation.
  assert(tracker.setPath({{1.2, 0, kPi / 2}, {1.2, 0, kPi / 4}}, 0.1));
  assertWalking(tracker.sample(0.5), 0, 0);
  command = tracker.sample(1.0 + pivotDuration(kPi / 4) / 2);
  assert(command.yaw_rate > 0);
  near(command.vx, 0.0);
  near(command.vy, 0.0);
  assertTurnCompleted(tracker.sample(1.0 + pivotDuration(kPi / 4) + 1e-9), kPi / 4, 1.2);

  for (const double angle : {-kPi / 4, kPi / 4}) {
    assert(tracker.setTurn(angle));
    const double duration = pivotDuration(angle);
    const auto turning = tracker.sample(duration / 2);
    assert(turning.turning && std::signbit(turning.yaw_rate) == std::signbit(angle));
    near(turning.vx, 0.0);
    near(turning.vy, 0.0);
    assertTurnCompleted(tracker.sample(duration + 1e-9), angle);
  }
  assert(!tracker.setTurn(0.0));

  assert(tracker.setPath({{0, 0, 0}}, 0.2));
  command = tracker.sample(0.1);
  assert(!command.finished && command.vx == 0.0 && command.vy == 0.0 && command.yaw_rate == 0.0);
  assert(tracker.sample(0.2).finished);
  tracker.clear();
  assert(!tracker.hasPath());
}
