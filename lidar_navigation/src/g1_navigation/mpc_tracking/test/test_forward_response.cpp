#include "mpc_tracking/forward_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using g1_forward::Point;
using g1_forward::Tracker;
using g1_se2::Pose;
using g1_se2::pi;

namespace {
constexpr double dt = 0.01;

void require(bool ok, const std::string &why) {
  if (!ok) throw std::runtime_error(why);
}

struct Response {
  const char *name;
  double delay_s, linear_tau_s, yaw_tau_s;
  bool bridge_cap;
};

struct Scenario {
  std::string name;
  std::vector<Point> path;
  Pose start, goal;
  // Negative means an initial alignment is allowed without a count limit.
  int max_alignment_entries;
  bool replace;
};

std::vector<Point> sampled(double length, double amplitude, double frequency) {
  std::vector<Point> points;
  for (int i = 0; i <= static_cast<int>(length / 0.05); ++i) {
    const double x = length * i / static_cast<int>(length / 0.05);
    points.push_back({x, amplitude * std::sin(frequency * x)});
  }
  return points;
}

std::vector<Scenario> scenarios() {
  auto bend = sampled(8, 0.8, pi / 8);
  auto gentle_s_curve = sampled(8, 0.25, pi / 2);
  auto tight_s_curve = sampled(8, 0.5, pi / 2);
  return {
    {"long_gentle_bend", bend, {0, 0, 0}, {8, 0, -0.8 * pi / 8}, 0, false},
    {"gentle_s_curve", gentle_s_curve, {0, 0, 0}, {8, 0, 0.25 * pi / 2}, 0, false},
    {"tight_s_curve", tight_s_curve, {0, 0, 0}, {8, 0, 0.5 * pi / 2}, 1, false},
    {"same_goal_replacement", sampled(6, 0.18, pi / 6), {0, 0, 0},
      {6, 0, -0.18 * pi / 6}, 0, true},
    {"left_90", {{0, 0}, {0, 4}}, {0, 0, 0}, {0, 4, pi / 2}, -1, false},
    {"right_90", {{0, 0}, {0, -4}}, {0, 0, 0}, {0, -4, -pi / 2}, -1, false},
    {"left_near_180", {{0, 0}, {-4, 0.15}}, {0, 0, 0}, {-4, 0.15, pi - 0.04}, -1, false},
    {"right_near_180", {{0, 0}, {-4, -0.15}}, {0, 0, 0}, {-4, -0.15, -pi + 0.04}, -1, false},
    {"endpoint_behind", {{0, 0}, {1, 0}, {2, 0}}, {2.55, 0, 0}, {2, 0, 0}, -1, false},
  };
}

struct Metrics {
  bool reached{false}, replan{false};
  int alignment_entries{0}, tracking_samples{0}, yaw_sign_reversals{0};
  double time_s{0}, longest_stop_s{0}, tracking_min_v{std::numeric_limits<double>::infinity()};
  double max_deviation{0}, distance_m{0}, overshoot_m{0}, max_yaw_slope{0};
  double final_goal_distance{0};
  std::string reason;
};

Metrics run(const Scenario &s, const Response &response) {
  Tracker tracker;
  require(tracker.setPath(s.path, s.goal, false), s.name + ": path rejected");
  Pose pose = s.start;
  double measured_v = 0, measured_w = 0, previous_yaw = 0, stop_s = 0;
  int yaw_sign = 0;
  std::deque<std::pair<double, double>> delayed;
  const int delay_steps = static_cast<int>(std::lround(response.delay_s / dt));
  for (int i = 0; i < delay_steps; ++i) delayed.emplace_back(0, 0);
  Metrics m;
  std::string previous_mode;
  bool replaced = false;
  for (int i = 0; i < 6000; ++i) {
    // Replanning is an atomic path replacement for the same goal, after motion begins.
    if (s.replace && !replaced && i == 150) {
      require(tracker.setPath(sampled(6, -0.14, pi / 6), s.goal, true),
              s.name + ": replacement rejected");
      replaced = true;
    }
    const auto cmd = tracker.step(pose, dt, measured_w);
    require(std::isfinite(cmd.vx) && std::isfinite(cmd.yaw), s.name + ": nonfinite command");
    require(cmd.vx == 0 || (cmd.vx >= 0.6 - 1e-9 && cmd.vx <= 1 + 1e-9),
            s.name + ": forward request outside contract");
    require(std::abs(cmd.yaw) <= 0.8 + 1e-9, s.name + ": yaw request outside contract");
    const double yaw_slope = std::abs(cmd.yaw - previous_yaw) / dt;
    m.max_yaw_slope = std::max(m.max_yaw_slope, yaw_slope);
    require(yaw_slope <= 2.4 + 1e-5 || cmd.replan, s.name + ": yaw slew outside contract");
    if (std::abs(cmd.yaw) >= 0.05 && cmd.mode == "tracking") {
      const int sign = cmd.yaw > 0 ? 1 : -1;
      if (yaw_sign != 0 && sign != yaw_sign) ++m.yaw_sign_reversals;
      yaw_sign = sign;
    }
    if (i == 10 && (s.name == "left_90" || s.name == "left_near_180"))
      require(cmd.yaw > 0, s.name + ": wrong initial yaw sign");
    if (i == 10 && (s.name == "right_90" || s.name == "right_near_180"))
      require(cmd.yaw < 0, s.name + ": wrong initial yaw sign");
    if (cmd.mode == "tracking") {
      ++m.tracking_samples;
      m.tracking_min_v = std::min(m.tracking_min_v, cmd.vx);
      require(cmd.vx > 0, s.name + ": zero forward request while tracking");
    }
    if (cmd.mode == "aligning" && previous_mode != "aligning") ++m.alignment_entries;
    if (cmd.mode == "tracking" && previous_mode == "aligning")
      require(std::abs(cmd.heading_error) <= 30 * pi / 180 + 1e-6,
              s.name + ": alignment exited beyond 30 degrees");
    if (cmd.vx == 0 && cmd.mode == "aligning") {
      stop_s += dt;
      m.longest_stop_s = std::max(m.longest_stop_s, stop_s);
    } else stop_s = 0;
    m.max_deviation = std::max(m.max_deviation, cmd.deviation);
    m.time_s = (i + 1) * dt;
    m.reason = cmd.reason;
    if (cmd.reason == "goal_reached") { m.reached = true; break; }
    if (cmd.replan) { m.replan = true; break; }

    // These delays and time constants are numerical test inputs, not identified G1 dynamics.
    delayed.emplace_back(response.bridge_cap ? std::min(cmd.vx, 0.8) : cmd.vx, cmd.yaw);
    const auto applied = delayed.front();
    delayed.pop_front();
    measured_v += (applied.first - measured_v) * dt / response.linear_tau_s;
    measured_w += (applied.second - measured_w) * dt / response.yaw_tau_s;
    const Pose next = g1_se2::advance(pose, measured_v, 0, measured_w, dt);
    m.distance_m += g1_se2::distance(pose, next);
    pose = next;
    const double beyond = (pose.x - s.goal.x) * std::cos(s.goal.yaw) +
                          (pose.y - s.goal.y) * std::sin(s.goal.yaw);
    m.overshoot_m = std::max(m.overshoot_m, beyond);
    previous_yaw = cmd.yaw;
    previous_mode = cmd.mode;
  }
  m.final_goal_distance = g1_se2::distance(pose, s.goal);
  std::cout << response.name << (response.bridge_cap ? " cap" : " raw") << ' ' << s.name
            << " reach=" << m.reached << " replan=" << m.replan
            << " t=" << m.time_s << " stops=" << m.alignment_entries
            << " longest_stop=" << m.longest_stop_s << " min_track_v=" << m.tracking_min_v
            << " dev=" << m.max_deviation << " distance=" << m.distance_m
            << " overshoot=" << m.overshoot_m << " yaw_slope=" << m.max_yaw_slope
            << " yaw_reversals=" << m.yaw_sign_reversals
            << " final_error=" << m.final_goal_distance << " reason=" << m.reason << '\n';
  return m;
}
}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(3);
    const std::vector<Response> responses{
      {"nominal", 0, 0.18, 0.12, false},
      {"nominal", 0, 0.18, 0.12, true},
      {"delayed", 0.10, 0.18, 0.12, false},
      {"delayed", 0.10, 0.18, 0.12, true},
      {"slow", 0.20, 0.30, 0.24, false},
      {"slow", 0.20, 0.30, 0.24, true},
    };
    for (const auto &r : responses) for (const auto &s : scenarios()) {
      const auto m = run(s, r);
      require(m.reached && !m.replan, s.name + ": failed to reach goal without replan");
      require(m.distance_m < 12, s.name + ": excessive travel length");
      require(m.overshoot_m < 0.8, s.name + ": excessive terminal overshoot");
      if (s.name == "gentle_s_curve" || s.name == "tight_s_curve")
        require(m.yaw_sign_reversals >= 1, "S curve lacked tracking yaw reversal");
      // The tight S curve permits one geometry-limited alignment. The gentler
      // paths must keep moving, including across same-goal replacement.
      if (s.max_alignment_entries >= 0) {
        require(m.alignment_entries <= s.max_alignment_entries,
                s.name + ": repeated or unnecessary alignment");
        require(m.distance_m <= 1.5 * s.path.back().x,
                s.name + ": excessive path travel");
      }
    }
  } catch (const std::exception &e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
