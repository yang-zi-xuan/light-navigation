#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace g1_forward {

constexpr double kPlanarSpeed = 1.2;

struct Waypoint {
  double x{0}, y{0}, yaw{0};
};

struct Output {
  double vx{0}, vy{0}, yaw_rate{0}, reference_yaw{0}, progress{0};
  bool finished{false};
};

class Tracker {
public:
  bool setPath(std::vector<Waypoint> path, double pivot_duration) {
    if (path.empty() || !std::isfinite(pivot_duration) || pivot_duration <= 0.0) return false;

    std::vector<Segment> segments;
    segments.reserve(path.size());
    Waypoint previous;
    double elapsed = 0.0;
    double progress = 0.0;
    for (auto &waypoint : path) {
      if (!std::isfinite(waypoint.x) || !std::isfinite(waypoint.y) ||
          !std::isfinite(waypoint.yaw)) return false;
      waypoint.yaw = wrap(waypoint.yaw);
      const double dx = waypoint.x - previous.x;
      const double dy = waypoint.y - previous.y;
      const double distance = std::hypot(dx, dy);
      const double duration = distance > 0.0 ? distance / kPlanarSpeed : pivot_duration;
      const double yaw_delta = wrap(waypoint.yaw - previous.yaw);
      const double end = elapsed + duration;
      if (!std::isfinite(end) || end <= elapsed || !std::isfinite(progress + distance) ||
          !std::isfinite(yaw_delta / duration)) return false;

      segments.push_back({elapsed, end, progress, distance, std::atan2(dy, dx),
                          previous.yaw, yaw_delta, yaw_delta / duration});
      elapsed = end;
      progress += distance;
      previous = waypoint;
    }

    path_ = std::move(path);
    segments_ = std::move(segments);
    return true;
  }

  bool hasPath() const { return !segments_.empty(); }
  const std::vector<Waypoint> &path() const { return path_; }

  void clear() {
    segments_.clear();
    path_.clear();
  }

  Output sample(double elapsed) const {
    Output output;
    if (!hasPath()) return output;
    const auto &last = segments_.back();
    if (elapsed >= last.end) {
      output.finished = true;
      output.reference_yaw = path_.back().yaw;
      output.progress = last.progress + last.distance;
      return output;
    }

    elapsed = std::max(0.0, elapsed);
    const auto next = std::upper_bound(segments_.begin(), segments_.end(), elapsed,
      [](double time, const Segment &segment) { return time < segment.end; });
    const double phase = (elapsed - next->start) / (next->end - next->start);
    output.reference_yaw = wrap(next->start_yaw + phase * next->yaw_delta);
    output.yaw_rate = next->yaw_rate;
    output.progress = next->progress + phase * next->distance;
    if (next->distance > 0.0) {
      // The displacement is a straight chord in the start-of-trajectory frame.
      // Express the same velocity in the body frame as its commanded yaw changes.
      const double direction = next->direction - output.reference_yaw;
      output.vx = kPlanarSpeed * std::cos(direction);
      output.vy = kPlanarSpeed * std::sin(direction);
    }
    return output;
  }

private:
  struct Segment {
    double start, end, progress, distance, direction, start_yaw, yaw_delta, yaw_rate;
  };

  static double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

  std::vector<Waypoint> path_;
  std::vector<Segment> segments_;
};
}  // namespace g1_forward
