#pragma once

#include "mpc_tracking/forward_tracker.hpp"

namespace g1_forward {

// Called once per accepted localization scan. Sensor stamps drive the filter,
// independent of control ticks, DDS arrival order and trajectory generations.
class MotionEstimate {
public:
  const std::optional<BodyTwist> &value() const { return filtered_; }
  void clear() { filtered_.reset(); }

  void update(std::int64_t previous_stamp, Pose previous, std::int64_t stamp, Pose pose,
              std::optional<BodyTwist> raw) {
    if (stamp <= 0 || (previous_stamp > 0 && stamp <= previous_stamp)) return;
    const double dt = (stamp - previous_stamp) * 1e-9;
    const bool continuous = previous_stamp > 0 && stamp - previous_stamp <= kOdomTimeoutNs;
    if (!continuous) clear();
    if (!raw || !std::isfinite(raw->vx) || !std::isfinite(raw->vy) || !std::isfinite(raw->yaw_rate)) {
      if (!continuous || !finite(previous) || !finite(pose)) { clear(); return; }
      // Pose-only recordings: use the SE(2) logarithm of the relative motion.
      const double turn = wrap(pose.yaw - previous.yaw);
      const double half = turn * 0.5;
      const double heading = previous.yaw + half;
      const double c = std::cos(heading), s = std::sin(heading);
      const double scale = (std::abs(half) < 1e-5 ? 1.0 : half / std::sin(half)) / dt;
      const double dx = pose.x - previous.x, dy = pose.y - previous.y;
      raw = BodyTwist{(c * dx + s * dy) * scale, (-s * dx + c * dy) * scale, turn / dt};
    }
    if (!filtered_) { filtered_ = raw; return; }
    constexpr double time_constant_s = 0.06;
    const double alpha = -std::expm1(-dt / time_constant_s);
    filtered_->vx += alpha * (raw->vx - filtered_->vx);
    filtered_->vy += alpha * (raw->vy - filtered_->vy);
    filtered_->yaw_rate += alpha * (raw->yaw_rate - filtered_->yaw_rate);
  }

private:
  std::optional<BodyTwist> filtered_;
};

} // namespace g1_forward
