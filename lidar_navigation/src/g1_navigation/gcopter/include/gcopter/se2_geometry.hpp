#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

// Shared geometry for the SE(2) planner and velocity-response controller.
// No ROS types: the exact numerical core is exercised by standalone tests.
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
inline Pose interpolate(const Pose &a, const Pose &b, double t) {
  return {a.x + t * (b.x-a.x), a.y + t * (b.y-a.y),
          wrap(a.yaw + t * wrap(b.yaw-a.yaw))};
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

class DistanceGrid {
public:
  bool assign(int width, int height, double origin_x, double origin_y, double resolution,
              const std::vector<float> &values) {
    if (width <= 0 || height <= 0 || width > 10000 || height > 10000 ||
        !std::isfinite(origin_x) || !std::isfinite(origin_y) ||
        !std::isfinite(resolution) || resolution <= 0.0 ||
        static_cast<std::size_t>(width)*static_cast<std::size_t>(height) != values.size()) {
      valid_ = false;
      return false;
    }
    width_=width; height_=height; ox_=origin_x; oy_=origin_y; resolution_=resolution;
    values_=values; valid_=true;
    return true;
  }
  bool valid() const { return valid_; }
  int width() const { return width_; }
  int height() const { return height_; }
  double resolution() const { return resolution_; }
  double originX() const { return ox_; }
  double originY() const { return oy_; }
  double clearance(double x, double y) const {
    if (!valid_ || !std::isfinite(x) || !std::isfinite(y)) return -1.0;
    const double gx=(x-ox_)/resolution_, gy=(y-oy_)/resolution_;
    if (gx<0 || gy<0 || gx>=width_ || gy>=height_) return -1.0;
    const int ix=static_cast<int>(std::floor(gx)), iy=static_cast<int>(std::floor(gy));
    const double d=values_[static_cast<std::size_t>(iy)*width_+ix];
    if (std::isnan(d) || d==-std::numeric_limits<double>::infinity()) return -1.0;
    // Existing map_bridge uses +inf for the initial empty-map distance. Preserve
    // that convention; this does not establish that unobserved physical space is free.
    const double edge = std::min({x-ox_, y-oy_, ox_+width_*resolution_-x,
                                  oy_+height_*resolution_-y});
    if (std::isinf(d)) return edge;
    // SDF samples are at cell centers. Account for worst within-cell displacement.
    return std::min(edge, d - std::sqrt(0.5)*resolution_);
  }
  bool safe(const Pose &p, double radius) const {
    return finite(p) && std::isfinite(radius) && radius>=0.0 && clearance(p.x,p.y)>=radius;
  }
  bool segmentSafe(const Pose &a, const Pose &b, double radius) const {
    if (!valid_ || !finite(a) || !finite(b) || !std::isfinite(radius) || radius<0.0) return false;
    const double length=distance(a,b);
    if (!safe(a,radius) || !safe(b,radius) || !std::isfinite(length)) return false;
    const int n=std::max(1, static_cast<int>(std::ceil(length/(resolution_*0.5))));
    // Distance-to-obstacle is 1-Lipschitz. Half the inter-sample spacing covers
    // each interval between samples of the swept circular envelope.
    const double margin=length/(2.0*n);
    for (int i=0;i<=n;++i) if (!safe(interpolate(a,b,static_cast<double>(i)/n),radius+margin)) return false;
    return true;
  }
private:
  int width_{0},height_{0};
  double ox_{0.0},oy_{0.0},resolution_{0.1};
  bool valid_{false};
  std::vector<float> values_;
};
}  // namespace g1_se2
