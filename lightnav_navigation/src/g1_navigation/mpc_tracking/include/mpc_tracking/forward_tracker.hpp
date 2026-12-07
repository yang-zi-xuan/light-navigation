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
  double steering_yaw{}, lateral_intent{}, course_speed_limit{};
  double cross_track{}, heading_error{}, progress{};
  bool finished{};
  const char *phase{"idle"};
};

// Translational components are expressed in the current body frame.
struct BodyTwist { double vx{}, vy{}, yaw_rate{}; };

class Tracker {
public:
  bool setPath(const std::vector<Pose> &relative, Pose capture, double waypoint_dt,
               double rolling_horizon_s = 0) {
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
    // The confirmed arc must cover motion from exposure to receipt of the
    // next plan. Reaching the nominal speed first and then braking at every
    // short horizon produces a stop-and-go gait even on a straight corridor.
    course_speed_ = kPlanarSpeed;
    if (rolling_horizon_s > 0 && std::isfinite(rolling_horizon_s)) {
      // Leave the same response and braking distance used at the finite end:
      // length = v*(exposure-to-next-reply + response + one tick) + v²/(2*a).
      const double duration = rolling_horizon_s + kResponseTime + kPreviewStep;
      const double length = arc_.back();
      course_speed_ = std::min(kPlanarSpeed, 2*length /
          (duration + std::sqrt(duration*duration + 2*length/kLinearAcceleration)));
    }
    passed_end_ = false;
    pivot_only_ = std::all_of(points_.begin(), points_.end(), [&](Pose p) {
      return distance(p, capture) <= kPositionTolerance;
    });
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
    steering_yaw_.reset();
  }

  Output step(Pose body, double elapsed, std::optional<BodyTwist> measured = std::nullopt) {
    if (points_.empty() || !finite(body) || !std::isfinite(elapsed) || elapsed <= 0) return {};
    const auto velocity = measured && std::isfinite(measured->vx) && std::isfinite(measured->vy) &&
        std::isfinite(measured->yaw_rate) ? *measured : last_command_;
    const double c = std::cos(body.yaw), s = std::sin(body.yaw);
    BodyTwist world_velocity{c * velocity.vx - s * velocity.vy,
                             s * velocity.vx + c * velocity.vy, velocity.yaw_rate};

    const bool entering = !last_match_pose_;
    Pose matching_pose = body;
    if (pivot_only_) {
      matching_pose.x = points_.front().x;
      matching_pose.y = points_.front().y;
    }
    match(matching_pose, world_velocity);
    if (entering) {
      const auto cusp = std::lower_bound(cusps_.begin(), cusps_.end(), progress_);
      join_limit_ = cusp == cusps_.end() ? points_.size() - 1 : *cusp;
    }
    auto end_plane = endPlane(body);
    passed_end_ = passed_end_ || (end_plane && end_plane->remaining < -kPositionTolerance &&
                                  remainingArc() <= kPositionTolerance);
    if (join_limit_ < points_.size() - 1 && reachedReference(body, join_limit_)) {
      progress_ = join_limit_;
      const auto next = std::upper_bound(cusps_.begin(), cusps_.end(), join_limit_);
      join_limit_ = next == cusps_.end() ? points_.size() - 1 : *next;
      passed_end_ = false;
      end_plane = endPlane(body);
    }
    Output out;
    out.progress = progress_;
    out.course_speed_limit = course_speed_;
    if (join_limit_ == points_.size() - 1 && reachedReference(body, join_limit_)) {
      out.phase = passed_end_ ? "braking_past_end" : "settling";
      out.target = points_.back();
      if (passed_end_ || pivot_only_) {
        out.target.x = body.x;
        out.target.y = body.y;
      }
      out.steering_yaw = out.target.yaw;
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

    auto travel = travelReference(body);
    const bool orient_only = passed_end_ || pivot_only_ || travel.pivot;
    if (orient_only) {
      travel.heading = reference(travel.end).yaw;
      travel.strength = 0;
    }
    const double guidance = travel.strength * (1.0-travel.lateral);
    const double course_heading = travel.heading;
    if (steering_yaw_) {
      const double memory = std::exp(-elapsed/(kPreviewSamples*kPreviewStep))*guidance;
      travel.heading = wrap(travel.heading + memory*wrap(*steering_yaw_-travel.heading));
    }
    steering_yaw_ = travel.heading;
    auto command = previewCommand(body, world_velocity, c, s, travel, course_heading, out);
    if (orient_only) {
      command.vx = command.vy = 0;
      out.target.x = body.x;
      out.target.y = body.y;
    } else {
      // Pace a command only if it advances along the ordered curve. Scale
      // both components together to preserve the selected gait direction.
      const auto look = reference(travel.end);
      const double dx = look.x - foot.x, dy = look.y - foot.y;
      const double span = std::hypot(dx,dy);
      if (span > kPositionTolerance && course_speed_ < kPlanarSpeed) {
        const double tx = (c*dx + s*dy)/span, ty = (-s*dx + c*dy)/span;
        const double along = command.vx*tx + command.vy*ty;
        if (along > course_speed_) {
          const double scale = course_speed_/along;
          command.vx *= scale;
          command.vy *= scale;
        }
      }
      limitTranslation(command, travel, end_plane, velocity, c, s);
    }
    out.heading_error = wrap(out.target.yaw - body.yaw);
    out.phase = orient_only ? "orienting" : "tracking";
    return smooth(out, command, elapsed);
  }

private:
  static constexpr double kPositionTolerance = 0.035, kYawTolerance = 4.0 * kPi / 180.0;
  static constexpr double kYawRadius = 0.25; // SE(2) metric: metres per radian at this radius.
  static constexpr double kMaxYawRate = 1.57, kLinearAcceleration = 1.6, kAngularAcceleration = 2.4;
  static constexpr int kPreviewSamples = 5;
  static constexpr double kPreviewStep = 0.1, kResponseTime = 0.15; // seconds

  static double blend(double low, double high, double value) {
    const double t = std::clamp((value-low)/(high-low), 0.0, 1.0);
    return t*t*(3.0-2.0*t);
  }

  void prepareCurve() {
    cusps_.clear();
    join_limit_ = points_.size() - 1;
    std::array<double, 3> prior{};
    double prior_length = 0;
    angles_[0] = 0;
    arc_[0] = 0;
    for (std::size_t i = 0; i < join_limit_; ++i) {
      const Pose a = points_[i], b = points_[i+1];
      const double da = wrap(b.yaw - a.yaw);
      angles_[i+1] = angles_[i] + da;
      arc_[i+1] = arc_[i] + distance(a,b);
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

  struct EndPlane { double tx, ty, remaining; };
  std::optional<EndPlane> endPlane(Pose body) const {
    const auto end = points_[join_limit_];
    for (std::size_t i = join_limit_; i > 0; --i) {
      const auto a = points_[i-1];
      const double span = distance(a,end);
      if (span <= kPositionTolerance) continue;
      const double tx = (end.x-a.x)/span, ty = (end.y-a.y)/span;
      return EndPlane{tx,ty,(end.x-body.x)*tx+(end.y-body.y)*ty};
    }
    return {};
  }

  double remainingArc() const {
    const auto i = static_cast<std::size_t>(progress_);
    return arc_[join_limit_] - arc_[i] - distance(points_[i], reference(progress_));
  }

  bool reachedReference(Pose body, std::size_t end) const {
    const Pose goal = points_[end];
    const auto close = [&](Pose p) {
      return distance(p, goal) <= kPositionTolerance && std::abs(wrap(p.yaw-goal.yaw)) <= kYawTolerance;
    };
    if ((!pivot_only_ && !passed_end_ && distance(body, goal) > kPositionTolerance) ||
        std::abs(wrap(body.yaw-goal.yaw)) > kYawTolerance || !close(reference(progress_))) return false;
    // A loop or reversing turn can visit its goal pose before its ordered end.
    return std::all_of(points_.begin() + static_cast<std::size_t>(std::ceil(progress_)),
                       points_.begin() + end + 1, close);
  }

  struct Travel {
    double end{}, heading{}, lateral{}, strength{};
    double intent_x{}, intent_y{};
    bool pivot{};
  };

  Travel travelReference(Pose body) const {
    // Measure the intended travel in the MODEL poses' body axes. A delayed robot
    // facing sideways to a forward path must not turn that path into a sidestep.
    const Pose foot = reference(progress_);
    const double horizon = kPreviewSamples*kPreviewStep/dt_;
    const double end = std::min<double>(join_limit_, progress_+horizon);
    const Pose look = reference(end);
    Travel travel{end,look.yaw};
    if (distance(body,foot) <= kPositionTolerance) {
      // An explicit same-position turn can precede a translation in the window.
      // Look up to its last stationary pose until its heading has been attained.
      double pivot = progress_;
      for (double i = progress_; i < end;) {
        i = std::min(end,std::floor(i)+1);
        if (distance(foot,reference(i)) > kPositionTolerance) break;
        pivot = i;
      }
      const double yaw = reference(pivot).yaw;
      if (std::abs(wrap(yaw-foot.yaw)) > kYawTolerance && std::abs(wrap(yaw-body.yaw)) > 30*kPi/180) {
        travel.end = pivot;
        travel.heading = yaw;
        travel.pivot = true;
        return travel;
      }
    }
    const double start = std::max(0.0, end-horizon);
    double ahead = 0, side = 0, length = 0;
    Pose a = reference(start);
    for (double i = start; i < end;) {
      i = std::min(end, std::floor(i)+1);
      const Pose b = reference(i);
      const double dx = b.x-a.x, dy = b.y-a.y;
      const double yaw = a.yaw + 0.5*wrap(b.yaw-a.yaw);
      ahead += std::cos(yaw)*dx + std::sin(yaw)*dy;
      side += -std::sin(yaw)*dx + std::cos(yaw)*dy;
      length += std::hypot(dx,dy);
      a=b;
    }
    const double span = std::hypot(ahead,side);
    if (span < kPositionTolerance || length < kPositionTolerance) return travel;
    travel.intent_x = ahead / span;
    travel.intent_y = side / span;
    // A stable near-transverse course gets the entire lateral degree of freedom.
    // The transition spans 65–80 degrees from the longitudinal axis.
    travel.lateral = blend(65*kPi/180,80*kPi/180,std::atan2(std::abs(side),std::abs(ahead)));
    const Pose first = reference(start);
    const double tx = look.x-first.x, ty = look.y-first.y;
    const double chord = std::hypot(tx,ty);
    if (chord < kPositionTolerance) return travel;
    // LOS steering corrects lateral error against the projected foot, with a
    // spatial lookahead floor so a short or already passed segment cannot flip
    // the robot's heading. Close to the endpoint, blend back to its exact pose.
    const double cross = ((foot.y-body.y)*tx - (foot.x-body.x)*ty)/chord;
    const double sign = ahead < 0 ? -1.0 : 1.0;
    const double lookahead = 0.45 + 0.25*std::hypot(last_command_.vx,last_command_.vy);
    const double forward_heading = std::atan2(sign*ty,sign*tx) +
                                   std::atan2(cross,std::max(lookahead,distance(foot,look)));
    const double remaining = distance(body,look);
    travel.strength = blend(2*kPositionTolerance,0.30,remaining) * std::min(1.0,span/length);
    const double steering = travel.strength * (1.0-travel.lateral);
    const double correction = wrap(forward_heading-look.yaw);
    // Minor differences between the model yaw and the geometric tangent need
    // only small corrections. A substantial diagonal asks for the full turn.
    travel.heading = wrap(look.yaw + steering*correction*blend(0,20*kPi/180,std::abs(correction)));
    return travel;
  }

  void limitTranslation(BodyTwist &command, const Travel &travel, const std::optional<EndPlane> &end_plane,
                        BodyTwist velocity, double c, double s) const {
    if (end_plane) {
      // The along-route command must leave room for actuator lag and the
      // subsequent slew-limited deceleration before the finite horizon ends.
      const double tx = c*end_plane->tx + s*end_plane->ty;
      const double ty = -s*end_plane->tx + c*end_plane->ty;
      const bool terminal_window = travel.end == join_limit_;
      double remaining = terminal_window ? end_plane->remaining : remainingArc();
      const double closing = std::max(0.0,velocity.vx*tx+velocity.vy*ty);
      remaining = std::max(0.0,remaining - 0.5*kPositionTolerance -
                           (kResponseTime+kPreviewStep)*closing);
      const double max_speed = 2*remaining /
          (kPreviewStep + std::sqrt(kPreviewStep*kPreviewStep + 2*remaining/kLinearAcceleration));
      const double requested = command.vx*tx + command.vy*ty;
      const double excess = requested - (terminal_window ?
              std::clamp(requested, 0.0, max_speed) : std::min(requested, max_speed));
      command.vx -= excess*tx;
      command.vy -= excess*ty;
    }
    // These are held VELOCITY commands. Braking at the end of a forward,
    // lateral or reversing branch may reduce its along-course speed to zero;
    // crossing zero would ask the gait to travel back along that branch.
    const double along = command.vx * travel.intent_x + command.vy * travel.intent_y;
    if (along < 0) {
      command.vx -= along * travel.intent_x;
      command.vy -= along * travel.intent_y;
    }
  }

  BodyTwist previewCommand(Pose body, BodyTwist velocity, double c, double s, Travel travel,
                           double course_heading, Output &out) const {
    // First-order velocity response. For a held velocity u and measured initial v,
    // displacement(t) = carry*v + gain*u. The least-squares objective penalizes
    // errors at all preview samples plus departure from the previous command.
    const double prior = kResponseTime * kResponseTime;
    double denominator = prior;
    double terminal_weight = 0;
    const Pose end = points_[join_limit_];
    const double range = distance(body,end);
    // Only velocity closing on the endpoint contributes to its braking distance.
    // A sideways recovery should not brake the forward axis early.
    const double closing_speed = range > 1e-6
        ? std::max(0.0, (velocity.vx*(end.x-body.x) + velocity.vy*(end.y-body.y))/range) : 0;
    const double stopping_time = kResponseTime + closing_speed/(2.0*kLinearAcceleration);
    BodyTwist sum{prior * (c*last_command_.vx - s*last_command_.vy),
                  prior * (s*last_command_.vx + c*last_command_.vy), prior * last_command_.yaw_rate};
    out.steering_yaw = travel.heading;
    out.lateral_intent = travel.lateral;
    const double heading_shift = wrap(travel.heading-reference(travel.end).yaw);
    const double anchor = wrap(reference(progress_).yaw + heading_shift - body.yaw) - angleAlong(progress_);
    for (int k = 1; k <= kPreviewSamples; ++k) {
      const double t = k * kPreviewStep;
      const double index = std::min(travel.end, progress_ + t / dt_);
      out.target = reference(index);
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
      sum.vx += gain * (out.target.x - body.x - carry * velocity.vx);
      sum.vy += gain * (out.target.y - body.y - carry * velocity.vy);
      sum.yaw_rate += gain * (yaw_offset - carry * velocity.yaw_rate);
    }
    // Penalize yaw effort by its stopping time at the existing slew limit.
    // A large lateral offset can then be corrected without a rushed change
    // of heading. This weight is in seconds squared, like the position fit.
    constexpr double yaw_braking_time = kMaxYawRate / kAngularAcceleration;
    const double yaw_denominator = denominator + yaw_braking_time*yaw_braking_time;
    const double linear_denominator = denominator + terminal_weight;
    BodyTwist desired{(c*sum.vx + s*sum.vy)/linear_denominator, (-s*sum.vx + c*sum.vy)/linear_denominator,
                      std::clamp(sum.yaw_rate/yaw_denominator,-kMaxYawRate,kMaxYawRate)};
    const double speed = std::hypot(desired.vx,desired.vy);
    const double scale = speed > kPlanarSpeed ? kPlanarSpeed/speed : 1.0;
    const double forward = travel.strength*(1.0-travel.lateral);
    // The steering reference is filtered across replacements. Gate translation
    // against the actual new course so the smoothing cannot launch a misaligned step.
    const double error = wrap(course_heading-body.yaw);
    const double alignment = blend(12*kPi/180,65*kPi/180,std::abs(error));
    const double along = std::cos(error)*desired.vx + std::sin(error)*desired.vy;
    desired.vx += forward * (along-desired.vx);
    desired.vx *= scale * (1.0 - 0.90*travel.strength*travel.lateral) * (1.0-forward*alignment);
    desired.vy *= scale * (1.0 - 0.92*forward) * (1.0-forward*alignment);
    return desired;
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
  std::array<double, 11> arc_{};
  std::vector<std::size_t> cusps_;
  std::size_t join_limit_{};
  double progress_{}, dt_{}, course_speed_{kPlanarSpeed};
  std::optional<Pose> last_match_pose_;
  std::optional<double> steering_yaw_;
  bool passed_end_{}, pivot_only_{};
  BodyTwist last_command_{};
};
} // namespace g1_forward
