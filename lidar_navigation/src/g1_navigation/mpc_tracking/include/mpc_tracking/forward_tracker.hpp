#pragma once

#include "mpc_tracking/se2_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace g1_forward {

using g1_se2::Pose;
using g1_se2::wrap;

struct Config {
  double yaw_max{0.8}, yaw_rate_limit{2.4};
  double stop_radius{0.4}, yaw_tolerance{15.0*g1_se2::pi/180.0};
  double heading_kp{2.2}, rotation_exit_rate{0.35}, yaw_damping{0.2};
  double waypoint_speed_max{1.2}, waypoint_acceleration{1.2}, waypoint_position_kp{1.5};

  void validate() const {
    for (double value : {yaw_max,yaw_rate_limit,stop_radius,yaw_tolerance,heading_kp,rotation_exit_rate,
                         waypoint_speed_max,waypoint_acceleration,waypoint_position_kp}) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("invalid waypoint controller parameter");
      }
    }
    if (!std::isfinite(yaw_damping) || yaw_damping < 0.0 ||
        yaw_tolerance > g1_se2::pi || waypoint_speed_max > 1.2) {
      throw std::invalid_argument("inconsistent waypoint controller parameter");
    }
  }
};

struct Point {
  double x{0}, y{0}, s{0}, heading{0}, time{0};
};

struct Output {
  double vx{0}, vy{0}, yaw{0}, progress{0}, reference_yaw{0}, deviation{0};
  double heading_error{0}, speed_limit{0};
  std::string mode{"stopped"}, reason{"no_path"};
};

class Tracker {
public:
  explicit Tracker(Config config={}) : c_(config) { c_.validate(); }

  void clear() {
    path_.clear();
    waypoint_time_ = 0.0;
    projected_ = false;
    stop();
  }

  bool hasPath() const { return !path_.empty(); }
  const std::vector<Point> &path() const { return path_; }

  // The caller supplies the pose and time at each knot, including the initial pose.
  bool setPath(std::vector<Point> path) {
    if (path.size() < 2 || path.front().time != 0.0) return false;
    double previous_input_time = 0.0;
    path.front().s = 0.0;
    for (size_t i = 0; i < path.size(); ++i) {
      auto &point = path[i];
      if (!g1_se2::finite(Pose{point.x, point.y, point.heading}) ||
          !std::isfinite(point.time)) return false;
      point.heading = wrap(point.heading);
      if (i == 0) continue;
      const auto &previous = path[i - 1];
      const double dx = point.x - previous.x;
      const double dy = point.y - previous.y;
      const double input_dt = point.time - previous_input_time;
      const double distance = std::hypot(dx, dy);
      previous_input_time = point.time;
      const double dt = std::max(input_dt, distance / c_.waypoint_speed_max);
      point.time = previous.time + dt;
      point.s = previous.s + distance;
      if (input_dt <= 0.0 || !std::isfinite(point.time) || point.time <= previous.time ||
          !std::isfinite(point.s) || !std::isfinite(dx * dx + dy * dy) ||
          !std::isfinite(wrap(point.heading - previous.heading) / dt)) return false;
    }
    path_ = std::move(path);
    waypoint_time_ = 0.0;
    projected_ = false;
    return true;
  }

  Output step(Pose pose, double dt, double measured_yaw_rate) {
    Output output;
    if (!hasPath()) return output;
    if (!g1_se2::finite(pose) || !std::isfinite(dt) || dt <= 0.0) {
      stop();
      output.reason = "invalid_tracking_state";
      return output;
    }
    return stepWaypoints(pose, std::min(dt, 0.05), measured_yaw_rate);
  }

  void stop() { last_vx_ = last_vy_ = last_yaw_ = 0.0; }

private:
  // Start a newly committed path at the pose nearest the current robot pose.
  // Do not drive back to the anchor when it predates the request's inference.
  double waypointTimeAtPose(const Pose &pose) const {
    double best_score = std::numeric_limits<double>::infinity();
    double best_time = 0.0;
    for (size_t i = 1; i < path_.size(); ++i) {
      const auto &a = path_[i - 1];
      const auto &b = path_[i];
      const double dx = b.x - a.x;
      const double dy = b.y - a.y;
      const double square = dx * dx + dy * dy;
      const double dyaw = wrap(b.heading - a.heading);
      double fraction = 0.0;
      if (square > 1e-12) {
        fraction = std::clamp(((pose.x - a.x) * dx + (pose.y - a.y) * dy) / square,
                              0.0, 1.0);
      } else if (std::abs(dyaw) > 1e-6) {
        fraction = std::clamp(wrap(pose.yaw - a.heading) / dyaw, 0.0, 1.0);
      }
      const double score = std::hypot(pose.x - a.x - fraction * dx,
                                      pose.y - a.y - fraction * dy) +
        0.05 * std::abs(wrap(pose.yaw - a.heading - fraction * dyaw));
      if (score < best_score) {
        best_score = score;
        best_time = a.time + fraction * (b.time - a.time);
      }
    }
    return best_time;
  }

  Output stepWaypoints(const Pose &pose, double dt, double measured_yaw_rate) {
    if (!projected_) {
      waypoint_time_ = waypointTimeAtPose(pose);
      projected_ = true;
    }
    waypoint_time_ = std::min(path_.back().time, waypoint_time_ + dt);
    const bool final = waypoint_time_ >= path_.back().time;
    const auto next = std::upper_bound(path_.begin(), path_.end(), waypoint_time_,
      [](double time, const Point &point) { return time < point.time; });
    const auto &b = final ? path_.back() : *next;
    const auto &a = final ? b : *(next - 1);
    const double segment_dt = final ? 1.0 : b.time - a.time;
    const double fraction = (waypoint_time_ - a.time) / segment_dt;
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double dyaw = wrap(b.heading - a.heading);
    const double error_x = a.x + fraction * dx - pose.x;
    const double error_y = a.y + fraction * dy - pose.y;

    Output out;
    out.mode = final ? "terminal" : "tracking";
    out.reason = final ? "terminal_alignment" : "waypoint_tracking";
    out.progress = a.s + fraction * (b.s - a.s);
    out.deviation = std::hypot(error_x, error_y);
    out.reference_yaw = wrap(a.heading + fraction * dyaw);
    out.heading_error = wrap(out.reference_yaw - pose.yaw);
    out.speed_limit = c_.waypoint_speed_max;
    const bool in_position = final && out.deviation <= c_.stop_radius;
    const double world_vx = in_position ? 0.0 : dx / segment_dt + c_.waypoint_position_kp * error_x;
    const double world_vy = in_position ? 0.0 : dy / segment_dt + c_.waypoint_position_kp * error_y;
    const double speed = std::hypot(world_vx, world_vy);
    if (!std::isfinite(speed)) {
      stop();
      Output invalid;
      invalid.reason = "invalid_waypoint_velocity";
      return invalid;
    }
    const double scale = speed > c_.waypoint_speed_max ? c_.waypoint_speed_max / speed : 1.0;
    const double cosine = std::cos(pose.yaw);
    const double sine = std::sin(pose.yaw);
    const double target_vx = cosine * (world_vx * scale) + sine * (world_vy * scale);
    const double target_vy = -sine * (world_vx * scale) + cosine * (world_vy * scale);
    const double change_x = target_vx - last_vx_;
    const double change_y = target_vy - last_vy_;
    const double change = std::hypot(change_x, change_y);
    const double max_change = c_.waypoint_acceleration * dt;
    const double change_scale = change > max_change ? max_change / change : 1.0;
    out.vx = last_vx_ + change_x * change_scale;
    out.vy = last_vy_ + change_y * change_scale;
    const double actual_yaw = std::isfinite(measured_yaw_rate) ? measured_yaw_rate : last_yaw_;
    const bool yaw_aligned = final && std::abs(out.heading_error) <= c_.yaw_tolerance;
    const double omega = yaw_aligned ? 0.0 : dyaw / segment_dt +
      c_.heading_kp * out.heading_error - c_.yaw_damping * actual_yaw;
    if (!std::isfinite(omega)) {
      stop();
      Output invalid;
      invalid.reason = "invalid_waypoint_yaw";
      return invalid;
    }
    const double max_yaw_change = c_.yaw_rate_limit * dt;
    out.yaw = std::clamp(std::clamp(omega, -c_.yaw_max, c_.yaw_max),
                         last_yaw_ - max_yaw_change, last_yaw_ + max_yaw_change);
    if (in_position && yaw_aligned && std::abs(actual_yaw) <= c_.rotation_exit_rate &&
        out.vx == 0.0 && out.vy == 0.0 && out.yaw == 0.0) out.reason = "goal_reached";
    last_vx_ = out.vx;
    last_vy_ = out.vy;
    last_yaw_ = out.yaw;
    return out;
  }

  Config c_;
  std::vector<Point> path_;
  double waypoint_time_{0}, last_vx_{0}, last_vy_{0}, last_yaw_{0};
  bool projected_{false};
};
}  // namespace g1_forward
