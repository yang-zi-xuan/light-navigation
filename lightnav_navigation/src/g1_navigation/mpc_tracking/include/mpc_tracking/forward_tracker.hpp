#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace g1_forward {

constexpr double kPlanarSpeed = 1.2;
// Match the existing autonomous yaw limits in the bridge and G1 controller.
constexpr double kPivotYawSpeed = 1.57;
constexpr double kPivotYawAcceleration = 2.0;

struct Waypoint {
  double x{0}, y{0}, yaw{0};
};

struct Output {
  double vx{0}, vy{0}, yaw_rate{0}, reference_yaw{0}, progress{0};
  bool finished{false};
};

class Tracker {
public:
  bool setPath(const std::vector<Waypoint> &path, double pivot_duration) {
    if (path.empty() || !std::isfinite(pivot_duration) || pivot_duration <= 0.0) return false;

    std::vector<Segment> segments;
    segments.reserve(path.size());
    Waypoint previous;
    for (const auto &waypoint : path) {
      if (!std::isfinite(waypoint.x) || !std::isfinite(waypoint.y) ||
          !std::isfinite(waypoint.yaw)) return false;
      const double yaw = wrap(waypoint.yaw);
      const double dx = waypoint.x - previous.x;
      const double dy = waypoint.y - previous.y;
      const double distance = std::hypot(dx, dy);
      const double yaw_delta = wrap(yaw - previous.yaw);
      const bool pivot = yaw_delta != 0.0 && (distance == 0.0 ||
        (distance <= kPivotPositionTolerance && std::abs(yaw_delta) >= kPivotAngleTolerance));
      // Keep the pivot at its starting position so a run of small translation
      // steps cannot be mistaken for an in-place turn over a large distance.
      if (pivot && !segments.empty() && segments.back().pivot &&
          std::signbit(segments.back().yaw_delta) == std::signbit(yaw_delta)) {
        segments.back().yaw_delta += yaw_delta;
      } else {
        segments.push_back({pivot ? 0.0 : distance, std::atan2(dy, dx), previous.yaw, yaw_delta, pivot});
      }
      if (!pivot) previous = waypoint;
      previous.yaw = yaw;
    }

    double elapsed = 0.0;
    double progress = 0.0;
    for (auto &segment : segments) {
      double duration = segment.distance > 0.0 ? segment.distance / kPlanarSpeed : pivot_duration;
      if (segment.pivot) {
        const double angle = std::abs(segment.yaw_delta);
        segment.peak_yaw_speed = std::min(std::sqrt(angle * kPivotYawAcceleration), kPivotYawSpeed);
        const double ramp = segment.peak_yaw_speed / kPivotYawAcceleration;
        segment.turn_duration = angle / segment.peak_yaw_speed + ramp;
        duration = std::max(duration, segment.turn_duration);
      }
      const double end = elapsed + duration;
      if (!std::isfinite(end) || end <= elapsed || !std::isfinite(progress + segment.distance) ||
          !std::isfinite(segment.yaw_delta / duration)) return false;

      segment.start = elapsed;
      segment.end = end;
      segment.progress = progress;
      elapsed = end;
      progress += segment.distance;
    }

    final_yaw_ = previous.yaw;
    segments_ = std::move(segments);
    return true;
  }

  bool hasPath() const { return !segments_.empty(); }

  void clear() {
    segments_.clear();
    final_yaw_ = 0.0;
  }

  Output sample(double elapsed) const {
    Output output;
    if (!hasPath()) return output;
    const auto &last = segments_.back();
    if (elapsed >= last.end) {
      output.finished = true;
      output.reference_yaw = final_yaw_;
      output.progress = last.progress + last.distance;
      return output;
    }

    elapsed = std::max(0.0, elapsed);
    const auto next = std::upper_bound(segments_.begin(), segments_.end(), elapsed,
      [](double time, const Segment &segment) { return time < segment.end; });
    if (next->pivot) return samplePivot(*next, elapsed - next->start);
    const double phase = (elapsed - next->start) / (next->end - next->start);
    output.reference_yaw = wrap(next->start_yaw + phase * next->yaw_delta);
    output.yaw_rate = next->yaw_delta / (next->end - next->start);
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
  static constexpr double kPivotPositionTolerance = 0.02;
  static constexpr double kPivotAngleTolerance = 0.01;

  struct Segment {
    double distance, direction, start_yaw, yaw_delta;
    bool pivot;
    double start{0}, end{0}, progress{0}, peak_yaw_speed{0}, turn_duration{0};
  };

  static Output samplePivot(const Segment &segment, double elapsed) {
    const double ramp = segment.peak_yaw_speed / kPivotYawAcceleration;
    const double time = std::min(elapsed, segment.turn_duration);
    const double remaining = segment.turn_duration - time;
    const double speed = std::min({kPivotYawAcceleration * time, segment.peak_yaw_speed,
                                   kPivotYawAcceleration * remaining});
    // Integrate the angular ramp, cruise and braking so the next translation
    // starts in the planned heading after the angular command has slowed down.
    double angle = segment.peak_yaw_speed * (time - ramp / 2.0);
    if (time < ramp) angle = kPivotYawAcceleration * time * time / 2.0;
    else if (remaining < ramp) {
      angle = std::abs(segment.yaw_delta) - kPivotYawAcceleration * remaining * remaining / 2.0;
    }
    Output output;
    output.yaw_rate = std::copysign(speed, segment.yaw_delta);
    output.reference_yaw = wrap(segment.start_yaw + std::copysign(angle, segment.yaw_delta));
    output.progress = segment.progress;
    return output;
  }

  static double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

  double final_yaw_{0.0};
  std::vector<Segment> segments_;
};
}  // namespace g1_forward
