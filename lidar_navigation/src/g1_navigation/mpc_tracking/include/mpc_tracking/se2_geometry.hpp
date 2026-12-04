#pragma once

#include <cmath>

namespace g1_se2 {
constexpr double pi = 3.14159265358979323846;
struct Pose { double x{0.0}, y{0.0}, yaw{0.0}; };
inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline bool finite(const Pose &p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);
}
inline double distance(const Pose &a, const Pose &b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}
inline Pose advance(const Pose &p, double forward, double lateral, double yaw_rate, double dt) {
  // Exact constant-body-twist SE(2) exponential, with a stable straight limit.
  const double half = 0.5 * yaw_rate * dt;
  const double scale = std::abs(half)<1e-6 ? 1.0-half*half/6.0 : std::sin(half)/half;
  const double heading = p.yaw + half;
  return {p.x + (std::cos(heading)*forward-std::sin(heading)*lateral)*dt*scale,
          p.y + (std::sin(heading)*forward+std::cos(heading)*lateral)*dt*scale,
          wrap(p.yaw+yaw_rate*dt)};
}

}  // namespace g1_se2
