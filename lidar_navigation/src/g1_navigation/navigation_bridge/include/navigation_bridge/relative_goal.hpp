#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

namespace navigation_bridge::relative_goal
{
using Stamp = std::int64_t;  // ROS nanoseconds; steady timestamps below are seconds.
struct Config
{
  std::string world_frame{"map"};
  std::string body_frame{"g1_base_link"};
  double history_s{10.0};       // Retained odometry ROS-time span.
  double request_max_age_s{5.0}; // Age of decision's reference observation, not arrival.
  double match_tolerance_s{0.06};
  double future_tolerance_s{0.05};
  double wait_s{0.25};          // Steady deadline for history to cover reference time.
  double odom_timeout_s{0.5};   // Both source age and steady arrival freshness.
  double max_gap_s{0.5};        // Break history on missing odometry intervals.
  std::size_t history_capacity{4096};
  std::size_t pending_capacity{32};
  std::size_t id_capacity{65536}; // Fail closed when session deduplication table fills.
};
struct Sample
{
  Stamp stamp{};
  std::string frame, child;
  double x{}, y{}, z{}, qx{}, qy{}, qz{}, qw{1.0};
};
struct Request
{
  Stamp stamp{};
  std::string frame, id;
  double x{}, y{}, delta_yaw{};
};
struct Result
{
  Request request;
  Stamp matched_stamp{};
  bool accepted{false};
  std::string reason;
  double x{}, y{}, z{}, yaw{};
};

// Single-owner core, called by a single-threaded ROS executor. No ROS or SDK I/O.
class Bridge
{
public:
  explicit Bridge(Config config = {}) : config_(std::move(config))
  {
    for (double value : {config_.history_s, config_.request_max_age_s,
         config_.match_tolerance_s, config_.wait_s, config_.odom_timeout_s,
         config_.max_gap_s}) {
      if (!std::isfinite(value) || value <= 0.0 || value > 86400.0)
        throw std::invalid_argument("relative_goal: positive finite time required, max 86400 s");
    }
    if (!std::isfinite(config_.future_tolerance_s) || config_.future_tolerance_s < 0 ||
        config_.future_tolerance_s > 1 || config_.history_s < config_.request_max_age_s ||
        config_.world_frame.empty() || config_.body_frame.empty() ||
        config_.world_frame == config_.body_frame || config_.history_capacity < 2 ||
        config_.pending_capacity == 0 || config_.id_capacity == 0)
      throw std::invalid_argument("relative_goal: invalid frames, history or capacity");
  }

  // Returns false for rejected input. Pending request results remain retrievable.
  bool odometry(const Sample &sample, Stamp now, double steady)
  {
    if (!clock(now, steady)) return false;
    if (!valid(sample) || sample.stamp > now + ns(config_.future_tolerance_s) ||
        now - sample.stamp > ns(config_.odom_timeout_s)) return false;
    if (!history_.empty() && sample.stamp <= history_.back().sample.stamp) return false;
    if (!history_.empty() &&
        (sample.stamp - history_.back().sample.stamp > ns(config_.max_gap_s) ||
         steady - history_.back().arrival > config_.odom_timeout_s)) {
      clearHistory("odometry_gap");
    }
    history_.push_back({sample, steady});
    while (history_.size() > config_.history_capacity ||
           sample.stamp - history_.front().sample.stamp > ns(config_.history_s))
      history_.pop_front();
    process(now, steady);
    return true;
  }

  void submit(const Request &request, Stamp now, double steady)
  {
    if (!clock(now, steady)) { reject(request, "invalid_clock"); return; }
    if (request.id.empty() || request.id.size() > 256) { reject(request, "invalid_request_id"); return; }
    if (ids_.count(request.id)) { reject(request, "duplicate_request_id"); return; }
    if (ids_.size() >= config_.id_capacity) { reject(request, "request_id_capacity"); return; }
    ids_.insert(request.id);
    if (request.frame != config_.body_frame) { reject(request, "reference_frame_mismatch"); return; }
    if (!std::isfinite(request.x) || !std::isfinite(request.y) || !std::isfinite(request.delta_yaw)) {
      reject(request, "nonfinite_request"); return;
    }
    if (request.stamp <= 0) { reject(request, "zero_reference_stamp"); return; }
    if (request.stamp > now + ns(config_.future_tolerance_s)) { reject(request, "future_reference_stamp"); return; }
    if (now - request.stamp > ns(config_.request_max_age_s)) { reject(request, "reference_too_old"); return; }
    // Watermark includes pending requests, so a later packet cannot reorder outputs.
    if (request.stamp <= request_watermark_) { reject(request, "out_of_order_request"); return; }
    if (pending_.size() >= config_.pending_capacity) { reject(request, "pending_capacity"); return; }
    request_watermark_ = request.stamp;
    pending_.push_back({request, steady});
    process(now, steady);
  }

  void tick(Stamp now, double steady)
  {
    if (!clock(now, steady)) return;
    if (!history_.empty() && steady - history_.back().arrival > config_.odom_timeout_s)
      clearHistory("odometry_stale");
    process(now, steady);
  }

  std::vector<Result> takeResults()
  {
    std::vector<Result> results;
    results.swap(results_);
    return results;
  }
  std::size_t historySize() const { return history_.size(); }

private:
  struct TimedSample { Sample sample; double arrival; };
  struct Pending { Request request; double arrival; };
  Config config_;
  std::deque<TimedSample> history_;
  std::deque<Pending> pending_;
  std::unordered_set<std::string> ids_;
  std::vector<Result> results_;
  Stamp last_now_{0}, request_watermark_{0};
  double last_steady_{-1.0};

  static Stamp ns(double seconds) { return static_cast<Stamp>(seconds * 1e9); }
  static double yaw(const Sample &s)
  {
    const double norm = s.qx*s.qx + s.qy*s.qy + s.qz*s.qz + s.qw*s.qw;
    return std::atan2(2*(s.qw*s.qz+s.qx*s.qy), norm-2*(s.qy*s.qy+s.qz*s.qz));
  }
  bool valid(const Sample &s) const
  {
    if (s.stamp <= 0 || s.frame != config_.world_frame || s.child != config_.body_frame) return false;
    for (double value : {s.x,s.y,s.z,s.qx,s.qy,s.qz,s.qw})
      if (!std::isfinite(value)) return false;
    const double norm = s.qx*s.qx+s.qy*s.qy+s.qz*s.qz+s.qw*s.qw;
    if (std::abs(norm-1.0) > 0.01) return false;
    // A vertical body forward axis has no horizontal heading.
    const double forward_x = norm-2*(s.qy*s.qy+s.qz*s.qz);
    const double forward_y = 2*(s.qw*s.qz+s.qx*s.qy);
    return std::hypot(forward_x, forward_y) > 1e-6;
  }
  void reject(const Request &request, const std::string &reason)
  {
    results_.push_back({request, 0, false, reason, 0, 0, 0, 0});
  }
  void clearHistory(const std::string &reason)
  {
    history_.clear();
    for (const auto &pending : pending_) reject(pending.request, reason);
    pending_.clear();
  }
  bool clock(Stamp now, double steady)
  {
    if (now <= 0 || !std::isfinite(steady) || steady < 0) {
      clearHistory("invalid_clock");
      request_watermark_ = 0;
      last_now_ = 0;
      last_steady_ = -1.0;
      return false;
    }
    if ((last_now_ && now < last_now_) || (last_steady_ >= 0 && steady < last_steady_)) {
      clearHistory("clock_reset");
      request_watermark_ = 0;
      // IDs deliberately survive a clock reset: an accepted request cannot replay.
    }
    last_now_ = now;
    last_steady_ = steady;
    return true;
  }
  void process(Stamp now, double steady)
  {
    while (!pending_.empty()) {
      const auto pending = pending_.front();
      const auto &request = pending.request;
      std::string reason;
      if (steady-pending.arrival > config_.wait_s) reason = "history_wait_timeout";
      else if (now-request.stamp > ns(config_.request_max_age_s)) reason = "reference_too_old";
      else if (history_.empty()) {
        if (steady-pending.arrival <= config_.wait_s) break;
        reason = "history_wait_timeout";
      } else if (steady-history_.back().arrival > config_.odom_timeout_s ||
                 now-history_.back().sample.stamp > ns(config_.odom_timeout_s)) reason = "odometry_stale";
      else if (request.stamp < history_.front().sample.stamp) reason = "reference_before_history";
      else if (request.stamp > history_.back().sample.stamp) {
        if (steady-pending.arrival <= config_.wait_s) break;
        reason = "history_wait_timeout";
      }
      if (!reason.empty()) { reject(request, reason); pending_.pop_front(); continue; }
      auto after = std::lower_bound(history_.begin(), history_.end(), request.stamp,
        [](const TimedSample &s, Stamp stamp) { return s.sample.stamp < stamp; });
      auto matched = after;
      if (after != history_.begin()) {
        auto before = std::prev(after);
        if (request.stamp-before->sample.stamp <= after->sample.stamp-request.stamp) matched = before;
      }
      const Sample &s = matched->sample;
      if (std::abs(request.stamp-s.stamp) > ns(config_.match_tolerance_s)) {
        reject(request, "no_sample_within_tolerance");
      } else {
        const double heading = yaw(s), c = std::cos(heading), sn = std::sin(heading);
        Result result{request, s.stamp, true, "accepted",
          s.x+c*request.x-sn*request.y, s.y+sn*request.x+c*request.y, s.z,
          std::remainder(heading+std::remainder(request.delta_yaw, 2*std::acos(-1.0)), 2*std::acos(-1.0))};
        if (!std::isfinite(result.x) || !std::isfinite(result.y)) reject(request, "goal_overflow");
        else results_.push_back(result);
      }
      pending_.pop_front();
    }
  }
};
}  // namespace navigation_bridge::relative_goal
