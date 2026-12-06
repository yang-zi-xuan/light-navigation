#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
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
    segment_ = 0;
    fraction_ = 0;
    return true;
  }
  const std::vector<Pose> &path() const { return points_; } // Element zero is the capture pose.
  bool hasPath() const { return !points_.empty(); }
  void clear() { points_.clear(); last_ = {}; aligning_ = false; }

  Output step(Pose body, double elapsed) {
    if (points_.empty() || !finite(body) || !std::isfinite(elapsed) || elapsed <= 0) return {};
    // Only measured position and heading advance the path. Wall time is used for command smoothing.
    for (; segment_ + 1 < points_.size();) {
      if (isPivot(segment_)) {
        std::size_t end = segment_ + 1;
        const double direction = wrap(points_[end].yaw - points_[segment_].yaw);
        while (end + 1 < points_.size() && isPivot(end) &&
               direction * wrap(points_[end + 1].yaw - points_[end].yaw) >= 0) ++end;
        if (std::abs(wrap(points_[end].yaw - body.yaw)) <= kYawTolerance) {
          segment_ = end;
          fraction_ = 0;
          continue;
        }
        return align(body, points_[end], elapsed);
      }
      if (distance(points_[segment_], points_[segment_ + 1]) < 0.003) {
        ++segment_;
        fraction_ = 0;
        continue;
      }
      const auto end = translationEnd();
      if (distance(body, points_[end]) <= kPositionTolerance) {
        segment_ = end;
        fraction_ = 0;
        continue;
      }
      return drive(body, end, elapsed);
    }
    const auto goal = points_.back();
    if (std::abs(wrap(goal.yaw - body.yaw)) > kYawTolerance) return align(body, goal, elapsed);
    Output out;
    out.target = goal;
    out.finished = true;
    out.progress = points_.size() - 1;
    out.phase = "waiting_for_trajectory";
    clear();
    return out;
  }

private:
  static constexpr double kPositionTolerance = 0.035, kYawTolerance = 4.0 * kPi / 180.0;
  static constexpr double kEnterAngle = 50.0 * kPi / 180.0, kExitAngle = 30.0 * kPi / 180.0;
  bool isPivot(std::size_t i) const {
    return distance(points_[i], points_[i+1]) <= 0.015 &&
           std::abs(wrap(points_[i+1].yaw - points_[i].yaw)) >= 0.015;
  }
  std::size_t translationEnd() const {
    std::size_t end = segment_ + 1;
    while (end + 1 < points_.size() && !isPivot(end)) ++end;
    return end;
  }
  Output align(Pose body, Pose target, double elapsed) {
    Output out;
    out.target = target;
    out.heading_error = wrap(target.yaw - body.yaw);
    out.progress = segment_ + fraction_;
    out.phase = "aligning";
    const bool braking = std::hypot(last_.vx, last_.vy) > 0.015;
    out.yaw_rate = braking ? 0.0 : std::clamp(2.2 * out.heading_error, -1.57, 1.57);
    return smooth(out, elapsed);
  }
  void project(Pose body, std::size_t end) {
    double best = 1e100, progress = segment_ + fraction_;
    const auto limit = std::min(end, segment_ + 5);
    for (std::size_t i = segment_; i < limit; ++i) {
      Pose a = points_[i], b = points_[i+1];
      double dx = b.x-a.x, dy = b.y-a.y, norm = dx*dx+dy*dy;
      if (norm < 1e-9) continue;
      double t = std::clamp(((body.x-a.x)*dx + (body.y-a.y)*dy) / norm, i==segment_?fraction_:0.0, 1.0);
      Pose candidate = interpolate(a,b,t);
      double score = distance(body,candidate) + 0.01 * std::abs(wrap(body.yaw - candidate.yaw));
      if (score < best) { best = score; progress = i + t; }
    }
    // Keep the final incoming segment when overshooting an endpoint; the endpoint remains a target.
    segment_ = std::min(static_cast<std::size_t>(progress), end-1);
    fraction_ = std::clamp(progress - segment_, 0.0, 1.0);
  }
  Output drive(Pose body, std::size_t end, double elapsed) {
    project(body,end);
    const Pose a = points_[segment_], b = points_[segment_+1];
    const auto foot = interpolate(a,b,fraction_);
    const double tangent = std::atan2(b.y-a.y,b.x-a.x);
    const double cross = -(body.x-foot.x)*std::sin(tangent) + (body.y-foot.y)*std::cos(tangent);
    const auto limit = std::min(end, segment_ + 5);
    const double curvature = std::abs(wrap(points_[limit].yaw - foot.yaw)) /
                             std::max(0.04,distance(foot,points_[limit]));
    double ahead = std::clamp(0.23 + 0.28 * std::hypot(last_.vx,last_.vy) - 0.045*curvature,0.10,0.60);
    Pose target = foot;
    for (std::size_t i = segment_ + 1; i <= limit; ++i) {
      const double length = distance(target, points_[i]);
      if (length > ahead) { target=interpolate(target,points_[i],ahead/length); break; }
      target=points_[i];
      ahead-=length;
    }
    const double dx=target.x-body.x, dy=target.y-body.y;
    const double x= std::cos(body.yaw)*dx + std::sin(body.yaw)*dy;
    const double y=-std::sin(body.yaw)*dx + std::cos(body.yaw)*dy;
    const double bearing=std::atan2(y,x);
    const double ref_yaw_error=wrap(target.yaw-body.yaw);
    const double slip_angle=std::abs(wrap(tangent-target.yaw));
    const bool side_step = std::abs(ref_yaw_error)<kExitAngle && slip_angle>kEnterAngle &&
                           slip_angle<kPi-kEnterAngle && std::abs(wrap(points_[limit].yaw-foot.yaw))<0.18 &&
                           distance(foot,points_[end])<=0.60;
    if (!side_step) {
      if (x <= 0 || std::abs(bearing)>=kEnterAngle) aligning_=true;
      if (std::abs(bearing)<=kExitAngle) aligning_=false;
    } else aligning_=false;
    if (aligning_) return align(body,{target.x,target.y,wrap(body.yaw+bearing)},elapsed);
    Output out;
    out.target=target;
    out.cross_track=cross;
    out.progress=segment_+fraction_;
    out.heading_error=side_step ? ref_yaw_error : bearing;
    out.phase=side_step?"lateral_tracking":"tracking";
    const double remaining=distance(body,points_[end]);
    const double reference_speed=distance(a,b)/dt_;
    const double demand=std::min({kPlanarSpeed,reference_speed,std::sqrt(2.0*1.5*remaining)});
    if (side_step) {
      const double length=std::max(0.001,std::hypot(x,y));
      out.vx=std::max(0.0,demand*x/length);
      out.vy=std::clamp(demand*y/length,-0.25,0.25);
      out.yaw_rate=std::clamp(1.4*ref_yaw_error,-0.8,0.8);
    } else {
      out.vx=demand*std::max(0.20,std::cos(bearing));
      const double track_error=wrap(tangent-body.yaw);
      if (std::abs(track_error)<kExitAngle && std::abs(ref_yaw_error)<kExitAngle)
        out.vy=std::clamp(-1.2*cross*std::cos(track_error),-0.25,0.25);
      out.yaw_rate=std::clamp(2.0*out.vx*y/std::max(0.01,dx*dx+dy*dy),-1.57,1.57);
    }
    return smooth(out,elapsed);
  }
  Output smooth(Output out, double step) {
    const double dt=std::min(step,0.2);
    const double diff=std::hypot(out.vx-last_.vx,out.vy-last_.vy);
    const double blend=diff>0 ? std::min(1.0,1.6*dt/diff) : 1.0;
    out.vx=last_.vx + blend*(out.vx-last_.vx);
    out.vy=last_.vy + blend*(out.vy-last_.vy);
    const double norm=std::hypot(out.vx,out.vy);
    if (norm>kPlanarSpeed) {out.vx*=kPlanarSpeed/norm;out.vy*=kPlanarSpeed/norm;}
    out.yaw_rate=last_.yaw_rate+std::clamp(out.yaw_rate-last_.yaw_rate,-2.4*dt,2.4*dt);
    last_=out;
    return out;
  }
  std::vector<Pose> points_;
  std::size_t segment_{};
  double fraction_{}, dt_{};
  bool aligning_{};
  Output last_{};
};
} // namespace g1_forward
