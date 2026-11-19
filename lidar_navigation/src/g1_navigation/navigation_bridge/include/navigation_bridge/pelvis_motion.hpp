#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <deque>

namespace navigation_bridge
{
class PelvisMotion
{
public:
  void reset() { samples_.clear(); }

  // Positions are in odom, and linear velocities are in the pelvis frame.
  // Check both clocks so queued samples cannot manufacture a stationary interval.
  bool observe(std::int64_t source_ns, std::int64_t wall_ns, std::int64_t steady_ns,
               const std::array<double, 3> &position, const std::array<double, 3> &velocity)
  {
    if (source_ns <= 0 || source_ns > wall_ns || wall_ns - source_ns > kFreshNs ||
        steady_ns <= 0 || !finite(position) || !finite(velocity) ||
        std::hypot(velocity[0], velocity[1]) > kSpeedMps) {
      reset();
      return false;
    }
    if (!samples_.empty()) {
      const auto &last = samples_.back();
      if (source_ns <= last.source_ns || steady_ns <= last.steady_ns) {
        reset();
        return false;
      }
      if (source_ns - last.source_ns > kFreshNs || steady_ns - last.steady_ns > kFreshNs)
        reset();
    }
    const auto spans_window = [&](const Sample &sample) {
      return source_ns - sample.source_ns >= kWindowNs && steady_ns - sample.steady_ns >= kWindowNs;
    };
    // Keep the sample straddling the window boundary. Comparing every retained
    // position catches travel even if the reported velocity remains zero.
    while (samples_.size() > 1 && spans_window(samples_[1])) samples_.pop_front();
    for (const auto &sample : samples_) {
      if (std::hypot(position[0] - sample.x, position[1] - sample.y) > kDistanceM) {
        reset();
        break;
      }
    }
    // At the G1 pelvis estimator's 50 Hz a full window holds about 14 samples.
    if (samples_.size() >= 256) reset();
    samples_.push_back({source_ns, steady_ns, position[0], position[1]});
    return spans_window(samples_.front());
  }

private:
  struct Sample {
    std::int64_t source_ns, steady_ns;
    double x, y;
  };

  static bool finite(const std::array<double, 3> &v)
  { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }

  static constexpr std::int64_t kFreshNs = 100000000;
  static constexpr std::int64_t kWindowNs = 250000000;
  static constexpr double kSpeedMps = 0.04;
  static constexpr double kDistanceM = 0.01;
  std::deque<Sample> samples_;
};
}  // namespace navigation_bridge
