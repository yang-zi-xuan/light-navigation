#include "navigation_bridge/pelvis_motion.hpp"

#include <cstdlib>
#include <iostream>
#include <limits>

using navigation_bridge::PelvisMotion;
namespace
{
constexpr std::int64_t ms = 1000000;
constexpr std::int64_t wall_start = 20000 * ms;

void check(bool ok, const char *reason)
{
  if (!ok) { std::cerr << reason << '\n'; std::exit(1); }
}

bool at(PelvisMotion &m, int t_ms, double x = 0, double y = 0, double vx = 0, double vy = 0)
{
  const auto t = t_ms * ms;
  return m.observe(wall_start + t, wall_start + t + 2 * ms, t, {x, y, 0}, {vx, vy, 0});
}
}

int main()
{
  PelvisMotion m;
  for (int t = 10; t < 260; t += 10) check(!at(m, t), "short window must wait");
  check(at(m, 260), "full source and receive window establishes stationarity");
  check(at(m, 270, 0.003, -0.002, 0.01, -0.01), "slight sway stays within window");
  check(!at(m, 280, 0, 0, 0.03, -0.03), "horizontal speed norm exceeds threshold");
  check(!at(m, 290), "prior speed violation requires new position history");
  for (int t = 300; t <= 530; t += 10) check(!at(m, t), "short history after speed spike");
  check(at(m, 540), "stationarity recovers after movement");
  // The position field moves despite zero reported twist.
  for (int t = 550; t < 850; t += 10) at(m, t, (t - 540) * 0.00006);
  for (int t = 850; t <= 1550; t += 10)
    check(!at(m, t, (t - 540) * 0.00006), "rolling window must catch continuous translation");
  check(!at(m, 1680), "missing data breaks continuity");
  for (int t = 1690; t < 1930; t += 10) check(!at(m, t), "wait after gap");
  check(at(m, 1930), "recovers on new valid interval");
  check(!at(m, 1930), "duplicate source timestamp rejected");
  check(!at(m, 1940), "duplicate clears previous history");
  check(!at(m, 1900), "backwards timestamps rejected");
  check(!m.observe(wall_start, wall_start + 101 * ms, 2000 * ms, {}, {}), "old source stamp rejected");
  check(!m.observe(wall_start + ms, wall_start, 2010 * ms, {}, {}), "future source stamp rejected");
  check(!at(m, 2020, std::numeric_limits<double>::quiet_NaN()), "nonfinite position rejected");
  check(!at(m, 2030, 0, 0, std::numeric_limits<double>::infinity()), "nonfinite velocity rejected");
  // A burst with plausible source times still needs 250 ms of actual observation.
  for (int i = 0; i < 30; ++i) {
    const auto stamp = wall_start + (2040 + i * 10) * ms;
    check(!m.observe(stamp, stamp + ms, (2040 + i) * ms, {}, {}), "replayed burst rejected");
  }
}
