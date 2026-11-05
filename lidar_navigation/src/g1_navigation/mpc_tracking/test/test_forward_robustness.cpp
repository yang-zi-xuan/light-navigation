#include "mpc_tracking/forward_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using g1_forward::Config;
using g1_forward::Output;
using g1_forward::Point;
using g1_forward::Tracker;
using g1_se2::Pose;
using g1_se2::pi;

namespace {
constexpr double dt = 0.01;
constexpr double eps = 1e-8;
int checks = 0;
int cases = 0;
int failures = 0;

void require(bool condition, const std::string &what) {
  ++checks;
  if (!condition) throw std::runtime_error(what);
}

void checkOutput(const Output &out, const std::string &where) {
  require(std::isfinite(out.vx) && std::isfinite(out.yaw) &&
          std::isfinite(out.progress) && std::isfinite(out.reference_yaw) &&
          std::isfinite(out.deviation) && std::isfinite(out.heading_error) &&
          std::isfinite(out.curvature) && std::isfinite(out.speed_limit),
          where + ": nonfinite output");
  require((out.vx == 0 || (out.vx >= 0.6 - eps && out.vx <= 1.0 + eps)) &&
          std::abs(out.yaw) <= 0.8 + eps, where + ": command bounds");
  require(out.replan || out.mode == "tracking" || out.mode == "aligning" ||
          out.mode == "terminal" || out.mode == "stopped", where + ": mode");
  if (out.replan) {
    require(out.vx == 0 && out.yaw == 0, where + ": replan must stop");
    require(out.reason == "path_deviation" || out.reason == "short_path_outside_goal" ||
            out.reason == "degenerate_carrot", where + ": replan reason");
  }
}

void checkSlew(const Output &out, double prior, double interval, const std::string &where) {
  if (!out.replan && out.reason != "goal_reached")
    require(std::abs(out.yaw - prior) <= 2.4 * std::min(interval, 0.05) + eps,
            where + ": yaw slew");
}

template<class F> void run(const std::string &name, F test) {
  ++cases;
  try { test(); std::cout << "PASS " << name << '\n'; }
  catch (const std::exception &e) { ++failures; std::cerr << "FAIL " << name << ": " << e.what() << '\n'; }
}

std::vector<Point> line() { return {{0, 0}, {1, 0}, {2, 0}, {3, 0}}; }

void angleBoundaries() {
  for (double angle : {-50.001, -50., -30.001, -30., -29.999, -20., -10.,
                       0., 10., 20., 29.999, 30., 30.001, 50., 50.001}) {
    Tracker t;
    require(t.setPath(line(), {3, 0, 0}, false), "set line");
    auto out = t.step({0, 0, -angle * pi / 180}, dt, 0);
    checkOutput(out, "angle boundary");
    const double magnitude = std::abs(angle);
    if (magnitude < 50 - 1e-7) {
      const double expected = 1 - 0.4 * std::clamp((magnitude - 10) / 20, 0., 1.);
      require(out.mode == "tracking" && std::abs(out.vx - expected) < 1e-9,
              "moving angle mapping " + std::to_string(angle));
    } else if (magnitude >= 50) {
      require(out.mode == "aligning" && out.vx == 0,
              "50 degree enter " + std::to_string(angle));
    }
  }
}

void noisyWalking() {
  Tracker t;
  require(t.setPath(line(), {3, 0, 0}, false), "set line");
  double previous = 0;
  for (int i = 0; i < 4000; ++i) {
    const double angle = 29.5 * std::sin(i * 0.139) + 0.35 * std::sin(i * 2.49);
    const auto out = t.step({0.2, 0, -angle * pi / 180}, dt, 0);
    checkOutput(out, "noisy walking");
    checkSlew(out, previous, dt, "noisy walking");
    require(out.mode == "tracking" && out.vx >= 0.6 - eps && !out.replan,
            "sub-30 degree noise caused a stop");
    previous = out.yaw;
  }
}

void alignmentHandoff() {
  Tracker t;
  require(t.setPath(line(), {3, 0, 0}, false), "set line");
  double previous = 0;
  for (int i = 0; i < 20; ++i) {
    const auto out = t.step({0, 0, pi}, dt, 0);
    checkOutput(out, "aligning");
    checkSlew(out, previous, dt, "aligning");
    require(out.mode == "aligning" && out.vx == 0, "initial alignment");
    previous = out.yaw;
  }
  const auto out = t.step({0, 0, -20 * pi / 180}, dt, 0.9);
  checkOutput(out, "alignment handoff");
  checkSlew(out, previous, dt, "alignment handoff");
  require(out.mode == "tracking" && std::abs(out.vx - 0.8) < eps,
          "20 degree handoff waits for yaw rate");
}

void sameGoalReplacement() {
  Tracker t;
  require(t.setPath({{0, 0}, {0, 2}, {0, 4}}, {0, 4, pi / 2}, false), "set first");
  const auto first = t.step({0, 0, 0}, dt, 0);
  require(first.mode == "aligning", "first alignment");
  require(t.setPath({{0, 0}, {0.2, 2}, {0, 4}}, {0, 4, pi / 2}, true), "replace");
  const auto second = t.step({0, 0, 0}, dt, 0);
  checkOutput(second, "same goal replacement");
  checkSlew(second, first.yaw, dt, "same goal replacement");
  require(second.mode == "aligning" && second.yaw >= first.yaw - eps,
          "alignment continuity");
}

void badInputsAndRecovery() {
  Tracker t;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  require(t.setPath(line(), {3, 0, 0}, false), "set valid path");
  for (const auto &p : std::vector<std::vector<Point>>{{}, {{nan, 0}, {1, 0}},
                   {{0, 0}, {inf, 0}}, {{0, 0}, {0, nan}}}) {
    require(!t.setPath(p, {3, 0, 0}, true), "invalid path accepted");
    require(t.hasPath(), "rejected path removed valid path");
  }
  require(!t.setPath(line(), {inf, 0, 0}, true), "invalid goal accepted");
  for (double bad_dt : {0., -0.01, nan, inf}) {
    const auto out = t.step({0, 0, 0}, bad_dt, 0);
    checkOutput(out, "bad dt");
    require(out.vx == 0 && out.yaw == 0, "bad dt did not stop");
  }
  for (Pose bad : {Pose{nan, 0, 0}, Pose{0, inf, 0}, Pose{0, 0, nan}}) {
    const auto out = t.step(bad, dt, 0);
    checkOutput(out, "bad pose");
    require(out.vx == 0 && out.yaw == 0, "bad pose did not stop");
  }
  auto recovered = t.step({0, 0, 0}, dt, nan);
  checkOutput(recovered, "recovered input");
  require(recovered.mode == "tracking" && recovered.vx == 1, "input recovery");
  require(t.setPath({{0, 0}, {0, 0}, {1, 0}, {1, 0}, {3, 0}},
                    {3, 0, 0}, false), "duplicate path");
  auto duplicates = t.step({0, 0, 0}, dt, inf);
  checkOutput(duplicates, "duplicate path");
  require(duplicates.mode == "tracking", "duplicate path not executable");
  require(t.setPath({{0, 0}, {0, 0}, {0, 0}}, {2, 0, 0}, false), "coincident path");
  auto coincident = t.step({0, 0, 0}, dt, 0);
  checkOutput(coincident, "coincident path");
  require(coincident.replan && coincident.reason == "path_deviation",
          "coincident path did not request replan");
  require(t.setPath(line(), {3, 0, 0}, false), "recover path");
  require(t.step({0, 0, 0}, dt, 0).mode == "tracking", "path recovery");
}

void terminalAndNewGoal() {
  Tracker t;
  require(t.setPath(line(), {3, 0, 0}, false), "set first");
  auto done = t.step({2.8, 0, 0}, dt, 0);
  require(done.terminal && done.reason == "goal_reached" && done.vx == 0, "terminal reach");
  require(t.setPath(line(), {3, 0, 0}, true), "same goal path");
  done = t.step({0, 0, 0}, dt, 0);
  require(done.terminal && done.vx == 0, "same goal lost terminal latch");
  require(t.setPath({{0, 0}, {1, 0}, {2, 0}}, {2, 0, 0}, false), "new goal");
  const auto fresh = t.step({0, 0, 0}, dt, 0);
  checkOutput(fresh, "new goal");
  require(!fresh.terminal && fresh.vx > 0, "new goal retained terminal latch");
}

void antipodalSign() {
  for (double sign : {-1., 1.}) {
    Tracker t;
    require(t.setPath({{0, 0}, {-2, 0}}, {-2, 0, 0}, false), "antipodal path");
    double prior = 0;
    for (int i = 0; i < 80; ++i) {
      const auto out = t.step({0, 0, sign * (i % 2 ? -1e-5 : 1e-5)}, dt, 0);
      checkOutput(out, "antipodal");
      checkSlew(out, prior, dt, "antipodal");
      require(out.mode == "aligning" && out.yaw * sign > 0,
              "antipodal rotation reversed");
      prior = out.yaw;
    }
  }
}

void randomValidPaths() {
  std::mt19937 rng(20261102);
  std::uniform_real_distribution<double> bend(-0.18, 0.18);
  std::uniform_real_distribution<double> offset(-0.10, 0.10);
  for (int trial = 0; trial < 300; ++trial) {
    std::vector<Point> path{{0, 0}};
    double x = 0, y = 0;
    for (int j = 0; j < 15; ++j) {
      x += 0.2;
      y += bend(rng);
      path.push_back({x, y});
    }
    Tracker t;
    require(t.setPath(path, {x, y, 0}, false), "random path set");
    double prior = 0;
    for (int j = 0; j < 15; ++j) {
      const auto out = t.step({path[j].x, path[j].y + offset(rng), 0}, dt, 0);
      checkOutput(out, "random path");
      checkSlew(out, prior, dt, "random path");
      require(!out.replan, "valid nearby random path requested replan");
      prior = out.yaw;
    }
  }
}

void invalidParameters() {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::vector<Config> bad;
  Config c;
  c.speed_min = 0; bad.push_back(c);
  c = Config{}; c.speed_max = 0.5; bad.push_back(c);
  c = Config{}; c.yaw_max = nan; bad.push_back(c);
  c = Config{}; c.yaw_rate_limit = -1; bad.push_back(c);
  c = Config{}; c.rotate_exit_angle = c.rotate_enter_angle; bad.push_back(c);
  c = Config{}; c.full_speed_angle = c.rotate_exit_angle; bad.push_back(c);
  c = Config{}; c.rotate_enter_angle = pi / 2; bad.push_back(c);
  c = Config{}; c.yaw_damping = -0.1; bad.push_back(c);
  c = Config{}; c.yaw_damping = nan; bad.push_back(c);
  c = Config{}; c.min_rotation_command = 1; bad.push_back(c);
  for (const auto &value : bad) {
    bool rejected = false;
    try { Tracker t(value); (void)t; }
    catch (const std::invalid_argument &) { rejected = true; }
    require(rejected, "invalid config accepted");
  }
}

void invalidInputResetsYaw(bool invalid_pose) {
  Tracker t;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  require(t.setPath({{0, 0}, {0, 2}, {0, 4}}, {0, 4, pi / 2}, false),
          "set alignment path");
  Output before;
  for (int i = 0; i < 20; ++i) before = t.step({0, 0, 0}, dt, 0);
  require(before.mode == "aligning" && before.yaw > 0.2,
          "failed to establish nonzero yaw command");
  const auto stopped = invalid_pose ? t.step({nan, 0, 0}, dt, 0)
                                    : t.step({0, 0, 0}, 0, 0);
  checkOutput(stopped, "invalid input stop");
  require(stopped.vx == 0 && stopped.yaw == 0, "invalid input returned nonzero command");
  const auto recovered = t.step({0, 0, 0}, dt, 0);
  checkOutput(recovered, "invalid input recovery");
  require(recovered.mode == "aligning" && recovered.yaw > 0,
          "valid input did not resume alignment");
  require(recovered.yaw <= 2.4 * dt + eps,
          "yaw recovery used command baseline from before invalid input");
  require(stopped.reason == (invalid_pose ? "invalid_pose" : "invalid_dt"),
          "invalid input reason is not distinguishable");
}

void overflowingPathPreservesOldPath() {
  Tracker t;
  const double huge = std::numeric_limits<double>::max();
  require(t.setPath(line(), {3, 0, 0}, false), "set old valid path");
  const auto old = t.path();
  require(!t.setPath({{-huge, 0}, {huge, 0}}, {3, 0, 0}, true),
          "finite coordinates with infinite segment length accepted");
  require(t.path().size() == old.size(), "rejected overflow path replaced old path");
  const auto out = t.step({0, 0, 0}, dt, 0);
  checkOutput(out, "old path after overflow rejection");
  require(out.mode == "tracking" && out.vx == 1 && !out.replan,
          "old valid path cannot be tracked after overflow rejection");
}
} // namespace

int main() {
  run("angle_boundaries", angleBoundaries);
  run("noisy_walking", noisyWalking);
  run("alignment_handoff", alignmentHandoff);
  run("same_goal_replacement", sameGoalReplacement);
  run("bad_inputs_and_recovery", badInputsAndRecovery);
  run("terminal_and_new_goal", terminalAndNewGoal);
  run("antipodal_sign", antipodalSign);
  run("random_valid_paths", randomValidPaths);
  run("invalid_parameters", invalidParameters);
  run("invalid_pose_resets_yaw", [] { invalidInputResetsYaw(true); });
  run("invalid_dt_resets_yaw", [] { invalidInputResetsYaw(false); });
  run("overflow_path_preserves_old", overflowingPathPreservesOldPath);
  std::cout << "RESULT cases=" << cases << " checks=" << checks << " failures=" << failures << '\n';
  return failures ? 1 : 0;
}
