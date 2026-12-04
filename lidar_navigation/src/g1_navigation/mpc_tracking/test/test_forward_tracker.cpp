#include "mpc_tracking/forward_tracker.hpp"
#include <cassert>
#include <cmath>
#include <vector>
using namespace g1_forward;

void testWaypointTracking() {
  Tracker tracker;
  const std::vector<Point> path{
    {0, 0, 0, 0.0, 0.0}, {1, 1, 0, 0.6, 0.1}, {2, 2, 0, -0.6, 0.2}};
  assert(tracker.setPath(path));
  assert(tracker.path()[1].time >= std::sqrt(2.0) / 1.2);
  assert(std::abs(tracker.path()[1].heading - 0.6) < 1e-12);
  Output previous;
  Output output;
  double peak_reference_yaw = 0.0;
  for (int i = 0; i < 160; ++i) {
    output = tracker.step({0, 0, 0}, 0.01, 0.0);
    assert(output.vx > 0.0 && output.vy > 0.0);
    assert(std::hypot(output.vx, output.vy) <= 1.2 + 1e-12);
    assert(std::hypot(output.vx - previous.vx, output.vy - previous.vy) <= 0.012 + 1e-12);
    peak_reference_yaw = std::max(peak_reference_yaw, output.reference_yaw);
    previous = output;
  }
  assert(peak_reference_yaw > 0.58);
  assert(output.reference_yaw < peak_reference_yaw);

  // Replacement steers to the new path without a blanket stop or velocity jump.
  assert(tracker.setPath({{0, 0, 0, 0, 0}, {2, -2, 0, -0.3, 2}}));
  output = tracker.step({0, 0, 0}, 0.01, 0.0);
  assert(output.vx > 0.0);
  assert(std::hypot(output.vx - previous.vx, output.vy - previous.vy) <= 0.012 + 1e-12);
  assert(!tracker.setPath({{0, 0, 0, 0, 0}, {1, 1, 0, 0, 0}}));
  assert(tracker.path().back().y == -2.0);

  // Coincident positions can still carry a meaningful sequence of yaw values.
  tracker.clear();
  assert(tracker.setPath({{0, 0, 0, 0, 0}, {0, 0, 0, 0.8, 1}}));
  output = tracker.step({0, 0, 0}, 0.01, 0.0);
  assert(output.vx == 0.0 && output.vy == 0.0 && output.yaw > 0.0);
}

int main() {
  testWaypointTracking();
}
