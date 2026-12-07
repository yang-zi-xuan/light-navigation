#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <vector>

namespace g1_forward {

constexpr double kPlanarSpeed = 1.2;
constexpr double kPi = 3.14159265358979323846;
constexpr std::int64_t kOdomTimeoutNs = 500000000;
struct Pose { double x{}, y{}, yaw{}; };
inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline double distance(Pose a, Pose b) { return std::hypot(a.x - b.x, a.y - b.y); }
inline bool finite(Pose p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw); }
inline Pose interpolate(Pose a, Pose b, double t) {
  return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), wrap(a.yaw + t * wrap(b.yaw - a.yaw))};
}
inline Pose toWorld(Pose capture, Pose relative) {
  const double c = std::cos(capture.yaw), s = std::sin(capture.yaw);
  return {capture.x + c * relative.x - s * relative.y,
          capture.y + s * relative.x + c * relative.y, wrap(capture.yaw + relative.yaw)};
}

class OdomHistory {
public:
  enum class Update { Accepted, Discarded, Reset };
  struct Sample { std::int64_t stamp; Pose pose; };
  Update push(std::int64_t stamp, Pose pose) {
    if (stamp <= 0 || !finite(pose)) return Update::Discarded;
    bool reset = false;
    if (!samples_.empty()) {
      const auto &last = samples_.back();
      const auto gap = stamp - last.stamp;
      if (gap <= 0 && gap >= -kOdomTimeoutNs) return Update::Discarded;
      const double dt = static_cast<double>(gap) * 1e-9;
      reset = gap < 0 || gap > kOdomTimeoutNs || distance(last.pose, pose) > 0.2 + 3.0 * dt ||
          std::abs(wrap(last.pose.yaw - pose.yaw)) > 0.4 + 5.0 * dt;
    }
    if (reset) samples_.clear();
    samples_.push_back({stamp, pose});
    while (samples_.size() > 2 && (stamp - samples_.front().stamp > 8000000000LL || samples_.size() > 8192))
      samples_.pop_front();
    return reset ? Update::Reset : Update::Accepted;
  }
  std::optional<Pose> at(std::int64_t stamp) const {
    const auto next = std::lower_bound(samples_.begin(), samples_.end(), stamp,
        [](const Sample &s, std::int64_t time) { return s.stamp < time; });
    if (next == samples_.end()) return {};
    if (next->stamp == stamp) return next->pose;
    if (next == samples_.begin()) return {};
    const auto &prev = *std::prev(next);
    const auto gap = next->stamp - prev.stamp;
    if (gap > 300000000) return {};
    return interpolate(prev.pose, next->pose, static_cast<double>(stamp - prev.stamp) / gap);
  }
  const Sample *latest() const { return samples_.empty() ? nullptr : &samples_.back(); }
  std::int64_t firstStamp() const { return samples_.empty() ? 0 : samples_.front().stamp; }
  std::int64_t lastStamp() const { return samples_.empty() ? 0 : samples_.back().stamp; }
  bool fresh(std::int64_t now) const {
    const auto *last = latest();
    return last && now >= last->stamp - 50000000 && now - last->stamp <= kOdomTimeoutNs;
  }
  void clear() { samples_.clear(); }
private:
  std::deque<Sample> samples_;
};

struct Output {
  double vx{}, vy{}, yaw_rate{};
  Pose target{};
  double cross_track{}, heading_error{}, progress{};
  bool finished{};
  const char *phase{"idle"};
};

// Translational components are expressed in the current body frame.
struct BodyTwist { double vx{}, vy{}, yaw_rate{}; };

class Tracker {
public:
  bool setPath(const std::vector<Pose> &relative, Pose capture, double waypoint_dt) {
    if (relative.size() != 10 || !finite(capture) || !std::isfinite(waypoint_dt) || waypoint_dt <= 0)
      return false;
    std::vector<Pose> world{capture};
    for (auto point : relative) {
      if (!finite(point)) return false;
      auto converted = toWorld(capture, point);
      if (!finite(converted)) return false;
      world.push_back(converted);
    }
    points_ = std::move(world);
    dt_ = waypoint_dt;
    progress_ = 0;
    prepareCurve();
    last_match_pose_.reset();
    // Keep the actuator command across replacements, including its slew limits.
    return true;
  }

  const std::vector<Pose> &path() const { return points_; } // Element zero is the capture pose.
  bool hasPath() const { return !points_.empty(); }
  void clear() {
    points_.clear();
    cusps_.clear();
    join_limit_ = 0;
    last_command_ = {};
    last_match_pose_.reset();
    progress_ = 0;
  }

  Output step(Pose body, double elapsed, std::optional<BodyTwist> measured = std::nullopt) {
    if (points_.empty() || !finite(body) || !std::isfinite(elapsed) || elapsed <= 0) return {};
    const auto velocity = measured && std::isfinite(measured->vx) && std::isfinite(measured->vy) &&
        std::isfinite(measured->yaw_rate) ? *measured : last_command_;
    const double c = std::cos(body.yaw), s = std::sin(body.yaw);
    BodyTwist world_velocity{c * velocity.vx - s * velocity.vy,
                             s * velocity.vx + c * velocity.vy, velocity.yaw_rate};

    const bool entering = !last_match_pose_;
    match(body, world_velocity);
    if (entering) {
      const auto cusp = std::lower_bound(cusps_.begin(), cusps_.end(), progress_);
      join_limit_ = cusp == cusps_.end() ? points_.size() - 1 : *cusp;
    }
    if (join_limit_ < points_.size() - 1 && reachedReference(body, join_limit_)) {
      progress_ = join_limit_;
      const auto next = std::upper_bound(cusps_.begin(), cusps_.end(), join_limit_);
      join_limit_ = next == cusps_.end() ? points_.size() - 1 : *next;
    }
    Output out;
    out.progress = progress_;
    if (join_limit_ == points_.size() - 1 && reachedReference(body, join_limit_)) {
      out.phase = "settling";
      out.target = points_.back();
      out = smooth(out, {}, elapsed);
      // Allow the last commanded velocity to ramp down. Odometry must also be
      // slow enough that its predicted run-out fits inside the goal tolerances.
      if (std::hypot(out.vx, out.vy) > 1e-9 || std::abs(out.yaw_rate) > 1e-9 ||
          std::hypot(velocity.vx, velocity.vy) * kResponseTime > kPositionTolerance ||
          std::abs(velocity.yaw_rate) * kResponseTime > kYawTolerance)
        return out;
      out.finished = true;
      out.progress = points_.size() - 1;
      out.phase = "waiting_for_trajectory";
      clear();
      return out;
    }

    const auto foot = reference(progress_);
    const auto segment = std::min(static_cast<std::size_t>(progress_), points_.size() - 2);
    const double dx = points_[segment+1].x - points_[segment].x;
    const double dy = points_[segment+1].y - points_[segment].y;
    const double length = std::hypot(dx, dy);
    if (length > 0)
      out.cross_track = ((body.y - foot.y) * dx - (body.x - foot.x) * dy) / length;

    // Fit one constant velocity to the next ordered SE(2) references and solve again
    // next tick. Translation is holonomic. Yaw follows the reference orientation,
    // including for a lateral translation or a turn with coincident positions.
    const auto command = previewCommand(body, world_velocity, c, s, out.target);
    out.heading_error = wrap(out.target.yaw - body.yaw);
    out.phase = "tracking";
    return smooth(out, command, elapsed);
  }

private:
  static constexpr double kPositionTolerance = 0.035, kYawTolerance = 4.0 * kPi / 180.0;
  static constexpr double kYawRadius = 0.25; // SE(2) metric: metres per radian at this radius.
  static constexpr double kMaxYawRate = 1.57, kLinearAcceleration = 1.6, kAngularAcceleration = 2.4;
  static constexpr int kPreviewSamples = 5;
  static constexpr double kPreviewStep = 0.1, kResponseTime = 0.15; // seconds

  void prepareCurve() {
    cusps_.clear();
    join_limit_ = points_.size() - 1;
    std::array<double, 3> prior{};
    double prior_length = 0;
    angles_[0] = 0;
    for (std::size_t i = 0; i < join_limit_; ++i) {
      const Pose a = points_[i], b = points_[i+1];
      const double da = wrap(b.yaw - a.yaw);
      angles_[i+1] = angles_[i] + da;
      const std::array<double, 3> delta{b.x - a.x, b.y - a.y, kYawRadius * da};
      const double length = std::hypot(std::hypot(delta[0], delta[1]), delta[2]);
      if (length < 1e-8) continue;
      const double dot = delta[0]*prior[0] + delta[1]*prior[1] + delta[2]*prior[2];
      // Beyond 135 degrees the outgoing arc reverses more than it traverses
      // sideways. Fitting a single twist across both branches can cancel them.
      if (dot < -std::sqrt(0.5) * length * prior_length) cusps_.push_back(i);
      prior = delta;
      prior_length = length;
    }
  }

  double angleAlong(double progress) const {
    if (progress >= points_.size() - 1) return angles_.back();
    const auto i = static_cast<std::size_t>(progress);
    return angles_[i] + (progress - i) * (angles_[i+1] - angles_[i]);
  }

  Pose reference(double progress) const {
    if (progress >= points_.size() - 1) return points_.back();
    const auto i = static_cast<std::size_t>(progress);
    return interpolate(points_[i], points_[i+1], progress - i);
  }

  void match(Pose body, BodyTwist velocity) {
    // A replacement may start far behind the robot at the capture pose. Search its
    // entire curve once. On subsequent ticks limit the reachable arc by measured
    // motion and localization tolerance, so a nearby crossing cannot skip a loop.
    double remaining = std::numeric_limits<double>::infinity();
    if (last_match_pose_) {
      const Pose old = *last_match_pose_;
      remaining = std::hypot(distance(old, body), kYawRadius * wrap(body.yaw - old.yaw)) +
                  2.0 * kPositionTolerance;
    }
    last_match_pose_ = body;
    const double angular_velocity = kYawRadius * velocity.yaw_rate;
    const double speed = std::hypot(std::hypot(velocity.vx, velocity.vy), angular_velocity);
    const double travel = kPreviewStep * std::min(speed, kPlanarSpeed + kYawRadius * kMaxYawRate);
    double best = std::numeric_limits<double>::infinity();
    double selected = progress_;
    for (std::size_t i = static_cast<std::size_t>(progress_); i < join_limit_; ++i) {
      const Pose a = points_[i], b = points_[i+1];
      const double dx = b.x - a.x, dy = b.y - a.y, da = wrap(b.yaw - a.yaw);
      const double dz = kYawRadius * da;
      const double length_sq = dx*dx + dy*dy + dz*dz;
      const double low = std::max(0.0, progress_ - i);
      if (length_sq <= 1e-16) {
        if (!std::isfinite(best)) selected = i + 1;
        continue;
      }
      const double length = std::sqrt(length_sq);
      const double high = std::min(1.0, low + remaining / length);
      // At a crossing, branches with the observed direction of motion are a better
      // match. This contribution vanishes continuously as the robot stops.
      double direction_cost = 0;
      if (speed > 0) {
        const double cosine = (velocity.vx*dx + velocity.vy*dy + angular_velocity*dz) / (speed*length);
        direction_cost = 2.0 * travel*travel * (1.0 - std::clamp(cosine, -1.0, 1.0));
      }
      // The reference follows each segment's shortest yaw arc. Check adjacent
      // branches of the measured angle as the closest point may straddle +/-pi.
      const double angle = wrap(body.yaw - a.yaw);
      for (int turn = -1; turn <= 1; ++turn) {
        const double z = kYawRadius * (angle + turn * 2.0 * kPi);
        const double t = std::clamp(((body.x-a.x)*dx + (body.y-a.y)*dy + z*dz) / length_sq, low, high);
        const double ex = body.x - a.x - t*dx, ey = body.y - a.y - t*dy;
        const double ez = kYawRadius * wrap(angle - t*da);
        const double score = ex*ex + ey*ey + ez*ez + direction_cost;
        if (score < best) {
          best = score;
          selected = i + t;
        }
      }
      if (high < 1.0) break;
      remaining = std::max(0.0, remaining - (1.0 - low) * length);
    }
    progress_ = selected;
  }

  bool reachedReference(Pose body, std::size_t end) const {
    const Pose goal = points_[end];
    const auto close = [&](Pose p) {
      return distance(p, goal) <= kPositionTolerance && std::abs(wrap(p.yaw-goal.yaw)) <= kYawTolerance;
    };
    if (!close(body) || !close(reference(progress_))) return false;
    // A loop or reversing turn can visit its goal pose before its ordered end.
    return std::all_of(points_.begin() + static_cast<std::size_t>(std::ceil(progress_)),
                       points_.begin() + end + 1, close);
  }

  BodyTwist previewCommand(Pose body, BodyTwist velocity, double c, double s, Pose &target) const {
    // First-order velocity response. For a held velocity u and measured initial v,
    // displacement(t) = carry*v + gain*u. The least-squares objective penalizes
    // errors at all preview samples plus departure from the previous command.
    const double prior = kResponseTime * kResponseTime;
    double denominator = prior;
    double terminal_weight = 0;
    const double stopping_time = kResponseTime + std::hypot(velocity.vx, velocity.vy) /
                                                (2.0 * kLinearAcceleration);
    BodyTwist sum{prior * (c*last_command_.vx - s*last_command_.vy),
                  prior * (s*last_command_.vx + c*last_command_.vy), prior * last_command_.yaw_rate};
    const double anchor = wrap(reference(progress_).yaw - body.yaw) - angleAlong(progress_);
    for (int k = 1; k <= kPreviewSamples; ++k) {
      const double t = k * kPreviewStep;
      const double index = std::min<double>(join_limit_, progress_ + t / dt_);
      target = reference(index);
      const double yaw_offset = anchor + angleAlong(index);
      const double carry = -kResponseTime * std::expm1(-t / kResponseTime);
      const double gain = t - carry;
      if (index == join_limit_) {
        // Beyond an endpoint or reversing cusp the reference is at rest. Add
        // the squared predicted run-out distance: v*tau + v^2/(2*a).
        const double velocity_gain = carry / kResponseTime;
        const double weight = stopping_time * stopping_time * velocity_gain;
        terminal_weight += weight * velocity_gain;
        sum.vx -= weight * (1.0 - velocity_gain) * velocity.vx;
        sum.vy -= weight * (1.0 - velocity_gain) * velocity.vy;
      }
      denominator += gain * gain;
      sum.vx += gain * (target.x - body.x - carry * velocity.vx);
      sum.vy += gain * (target.y - body.y - carry * velocity.vy);
      sum.yaw_rate += gain * (yaw_offset - carry * velocity.yaw_rate);
    }
    // Penalize yaw effort by its stopping time at the existing slew limit.
    // A large lateral offset can then be corrected without a rushed change
    // of heading. This weight is in seconds squared, like the position fit.
    constexpr double yaw_braking_time = kMaxYawRate / kAngularAcceleration;
    const double yaw_denominator = denominator + yaw_braking_time*yaw_braking_time;
    const double linear_denominator = denominator + terminal_weight;
    return {(c*sum.vx + s*sum.vy) / linear_denominator, (-s*sum.vx + c*sum.vy) / linear_denominator,
            std::clamp(sum.yaw_rate / yaw_denominator, -kMaxYawRate, kMaxYawRate)};
  }

  Output smooth(Output out, BodyTwist desired, double elapsed) {
    const double dt = std::min(elapsed, 0.2);
    const double speed = std::hypot(desired.vx, desired.vy);
    if (speed > kPlanarSpeed) {
      desired.vx *= kPlanarSpeed / speed;
      desired.vy *= kPlanarSpeed / speed;
    }
    const double dx = desired.vx - last_command_.vx, dy = desired.vy - last_command_.vy;
    const double delta = std::hypot(dx, dy);
    const double scale = delta > 0 ? std::min(1.0, kLinearAcceleration * dt / delta) : 1.0;
    out.vx = last_command_.vx + scale * dx;
    out.vy = last_command_.vy + scale * dy;
    const double max_change = kAngularAcceleration * dt;
    out.yaw_rate = last_command_.yaw_rate +
        std::clamp(desired.yaw_rate - last_command_.yaw_rate, -max_change, max_change);
    last_command_ = {out.vx, out.vy, out.yaw_rate};
    return out;
  }

  std::vector<Pose> points_;
  std::array<double, 11> angles_{};
  std::vector<std::size_t> cusps_;
  std::size_t join_limit_{};
  double progress_{}, dt_{};
  std::optional<Pose> last_match_pose_;
  BodyTwist last_command_{};
};
} // namespace g1_forward
