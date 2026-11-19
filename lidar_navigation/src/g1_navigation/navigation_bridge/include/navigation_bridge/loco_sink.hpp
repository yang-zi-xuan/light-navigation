#pragma once
// Official locomotion output for the SDK outlet, without DDS. The outlet core
// calls the sink under its output lock, so the sink only fills a mailbox; one
// worker thread owns every blocking RPC to the official controller.
#include "navigation_bridge/outlet_core.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace navigation_bridge
{
// The calls this outlet makes to the official controller. Zero means success.
class LocoApi
{
public:
  virtual ~LocoApi() = default;
  // Body frame: vx forward, vy left, omega counter-clockwise; held for `duration_s`.
  virtual int setVelocity(float vx, float vy, float omega, float duration_s) = 0;
  virtual int fsm(int &fsm_id, int &fsm_mode) = 0;
  // Name of the active motion mode; empty when the official controller is released.
  virtual int mode(std::string &name) = 0;
  virtual int setFsmId(int) {return -1;}
};

struct LocoConfig
{
  // The same encoder scales the ROS adapter and the tool layer use for this controller.
  double deadband{0.0};
  double forward_speed_mps{0.6};
  double backward_speed_mps{0.4};
  double lateral_speed_mps{0.3};
  double yaw_speed_rad_s{0.8};
  double send_period_s{0.05};
  // How long the controller keeps one command: its own watchdog if this process dies.
  double command_duration_s{0.4};
  double neutral_duration_s{0.2};
  double poll_period_s{0.5};
  int failure_limit{3};
  std::vector<int> walking_fsm_ids{500, 501, 801};
  std::vector<int> walking_fsm_modes{};  // empty: any mode of a walking state
  // Explicit opt-in after an arm SDK probe; never authorizes body velocity.
  std::vector<int> arm_only_fsm_ids{};
  std::vector<int> arm_only_fsm_modes{0};
};

inline bool validLocoConfig(const LocoConfig &c)
{
  const auto positive = [](double value) {return std::isfinite(value) && value > 0.0;};
  const bool disjoint = std::none_of(c.arm_only_fsm_ids.begin(), c.arm_only_fsm_ids.end(), [&](int id) {
    return std::find(c.walking_fsm_ids.begin(), c.walking_fsm_ids.end(), id) != c.walking_fsm_ids.end();
  });
  return std::isfinite(c.deadband) && c.deadband >= 0.0 && c.deadband < 1.0 &&
         positive(c.forward_speed_mps) && positive(c.backward_speed_mps) &&
         positive(c.lateral_speed_mps) && positive(c.yaw_speed_rad_s) &&
         positive(c.send_period_s) && positive(c.command_duration_s) && positive(c.neutral_duration_s) &&
         positive(c.poll_period_s) && c.command_duration_s > c.send_period_s &&
         c.failure_limit > 0 && !c.walking_fsm_ids.empty() &&
         (c.arm_only_fsm_ids.empty() || !c.arm_only_fsm_modes.empty()) && disjoint;
}

struct LocoVelocity {float vx{0.0F}, vy{0.0F}, omega{0.0F};};

// Inverse of command_converter.hpp's encodeAxis.
inline double decodeAxis(double axis, double positive_scale, double negative_scale, double deadband)
{
  if (!std::isfinite(axis)) return 0.0;
  const double magnitude = std::min(std::abs(axis), 1.0);
  if (magnitude <= deadband) return 0.0;
  const double normalized = (magnitude - deadband) / (1.0 - deadband);
  return std::copysign(normalized * (axis >= 0.0 ? positive_scale : negative_scale), axis);
}

inline LocoVelocity decodeAxes(const OutletAxes &axes, const LocoConfig &config)
{
  LocoVelocity out;
  out.vx = static_cast<float>(decodeAxis(axes.ly, config.forward_speed_mps, config.backward_speed_mps, config.deadband));
  // Joystick lx and rx are positive to the right; vy and omega are positive to the left.
  out.vy = static_cast<float>(-decodeAxis(axes.lx, config.lateral_speed_mps, config.lateral_speed_mps, config.deadband));
  out.omega = static_cast<float>(-decodeAxis(axes.rx, config.yaw_speed_rad_s, config.yaw_speed_rad_s, config.deadband));
  return out;
}

class LocoSink final : public OutletSink
{
public:
  explicit LocoSink(const LocoConfig &config) : config_(config) {}
  bool write(const OutletAxes &axes) override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    target_ = decodeAxes(axes, config_); active_ = true; neutral_pending_ = false;
    return true;
  }
  bool neutral() override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    active_ = false; neutral_pending_ = true;
    return true;
  }
  // Worker side. `neutral` is reported once per stop.
  bool take(LocoVelocity &target, bool &neutral)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    target = target_; neutral = neutral_pending_; neutral_pending_ = false;
    return active_;
  }
private:
  LocoConfig config_;
  std::mutex mutex_;
  LocoVelocity target_;
  bool active_{false}, neutral_pending_{false};
};

struct LocoObservation
{
  bool walking{false};
  int fsm_id{0}, fsm_mode{0};
  ControllerState state{ControllerState::Unknown};
  std::string mode_name;
  bool fresh{false};
};

// The worker thread's work, one step at a time so it can be tested without threads.
class LocoDriver
{
public:
  explicit LocoDriver(const LocoConfig &config) : config_(config) {}

  // Returns the controller's state whenever it was polled in this step.
  std::optional<LocoObservation> step(std::int64_t now, LocoApi &api, LocoSink &sink)
  {
    std::optional<LocoObservation> seen;
    if (!polled_ || now - last_poll_ns_ >= ns(config_.poll_period_s) || poll_now_) {
      seen = poll(api);
      polled_ = true; poll_now_ = false; last_poll_ns_ = now;
    }
    LocoVelocity target; bool neutral = false;
    const bool active = sink.take(target, neutral);
    if (neutral) {
      // One short zero, then silence: the handheld owns the controller again.
      if (walking_) send(api, {}, config_.neutral_duration_s);
      sending_ = false;
    } else if (active && walking_ && (!sending_ || now - last_send_ns_ >= ns(config_.send_period_s))) {
      send(api, target, config_.command_duration_s);
      sending_ = true; last_send_ns_ = now;
    }
    return seen;
  }
  // Last act of the worker: never leave a velocity in effect.
  void finish(LocoApi &api, LocoSink &sink)
  {
    LocoVelocity target; bool neutral = false;
    sink.take(target, neutral);
    if (sending_ || (neutral && walking_))
      api.setVelocity(0.0F, 0.0F, 0.0F, static_cast<float>(config_.neutral_duration_s));
    sending_ = false;
  }
  unsigned long sendFailures() const {return send_failures_total_;}
  unsigned long pollFailures() const {return poll_failures_total_;}

private:
  static std::int64_t ns(double seconds) {return static_cast<std::int64_t>(seconds * 1e9);}
  bool walkingState(int fsm_id, int fsm_mode, const std::string &mode_name) const
  {
    const auto &ids = config_.walking_fsm_ids; const auto &modes = config_.walking_fsm_modes;
    return std::find(ids.begin(), ids.end(), fsm_id) != ids.end() &&
           (fsm_id != kWalkRunFsmId || (mode_name == "ai" && isWalkRunOperatingMode(fsm_id, fsm_mode))) &&
           (modes.empty() || std::find(modes.begin(), modes.end(), fsm_mode) != modes.end());
  }
  bool armOnlyState(int fsm_id, int fsm_mode, const std::string &mode_name) const
  {
    const auto &ids = config_.arm_only_fsm_ids; const auto &modes = config_.arm_only_fsm_modes;
    return mode_name == "ai" && std::find(ids.begin(), ids.end(), fsm_id) != ids.end() &&
           std::find(modes.begin(), modes.end(), fsm_mode) != modes.end();
  }
  LocoObservation poll(LocoApi &api)
  {
    LocoObservation out;
    int fsm_id = 0, fsm_mode = 0;
    const bool mode_ok = api.mode(out.mode_name) == 0;
    const bool fsm_ok = mode_ok && api.fsm(fsm_id, fsm_mode) == 0;
    if (!mode_ok || !fsm_ok) {
      ++poll_failures_total_;
      // A released controller answers the mode query but has no state machine.
      if (mode_ok && out.mode_name.empty()) {
        poll_failures_ = 0; out.state = ControllerState::Released;
      } else if (last_.state == ControllerState::ArmsOnly ||
                 (last_.walking && isWalkRunOperatingMode(last_.fsm_id, last_.fsm_mode))) {
        // Both walk-run velocity and stationary arm access require a current
        // successful observation. A failed poll revokes the previous result.
        ++poll_failures_; out.state = ControllerState::Unreachable;
      } else if (++poll_failures_ < config_.failure_limit && last_.state != ControllerState::Unknown) {
        auto cached = last_;
        cached.fresh = false; // a lost reply may keep walking but cannot authorize arm control
        return cached;
      } else {
        out.state = ControllerState::Unreachable;
      }
    } else {
      poll_failures_ = 0;
      out.fresh = true;
      out.fsm_id = fsm_id; out.fsm_mode = fsm_mode;
      if (out.mode_name.empty()) out.state = ControllerState::Released;
      else if (armOnlyState(fsm_id, fsm_mode, out.mode_name)) out.state = ControllerState::ArmsOnly;
      else if (!walkingState(fsm_id, fsm_mode, out.mode_name)) out.state = ControllerState::NotWalking;
      else if (send_failures_ >= config_.failure_limit) out.state = ControllerState::Unreachable;
      else out.state = ControllerState::Walking;
    }
    out.walking = out.state == ControllerState::Walking;
    walking_ = out.walking;
    if (!walking_) {sending_ = false; send_failures_ = 0;}
    last_ = out;
    return out;
  }
  void send(LocoApi &api, const LocoVelocity &target, double duration_s)
  {
    if (api.setVelocity(target.vx, target.vy, target.omega, static_cast<float>(duration_s)) == 0) {
      send_failures_ = 0;
      return;
    }
    ++send_failures_total_;
    // Refused commands: look at the controller again before the next one.
    if (++send_failures_ >= config_.failure_limit) poll_now_ = true;
  }

  LocoConfig config_;
  LocoObservation last_;
  std::int64_t last_poll_ns_{0}, last_send_ns_{0};
  int poll_failures_{0}, send_failures_{0};
  unsigned long poll_failures_total_{0}, send_failures_total_{0};
  bool polled_{false}, poll_now_{false}, walking_{false}, sending_{false};
};
}  // namespace navigation_bridge
