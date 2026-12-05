#pragma once

#include <algorithm>

#include "navigation_bridge/ipc_protocol.hpp"
#include "navigation_bridge/remote_input.hpp"

namespace navigation_bridge
{
// No DDS/ROS dependencies: the SDK process serializes transitions with its output lock.
class ManualGate
{
public:
  explicit ManualGate(std::uint64_t boot_id, bool fusion, double deadband = 0.15,
    std::int64_t remote_timeout_ns = 500000000)
  : boot_id_(boot_id ? boot_id : 1), epoch_(boot_id_), fusion_(fusion),
    deadband_(deadband), remote_timeout_ns_(remote_timeout_ns) {}
  void remote(float lx, float ly, float rx, std::uint16_t keys, std::int64_t now)
  {
    remote(lx, ly, rx, 0.0F, keys, now);
  }
  void remote(float lx, float ly, float rx, float ry, std::uint16_t keys, std::int64_t now)
  {
    remote({lx, ly, rx, ry, keys}, RemoteSource::WirelessController, now);
  }
  void remote(const RemoteInput &input, RemoteSource source, std::int64_t now)
  {
    const auto lx = input.lx, ly = input.ly, rx = input.rx, ry = input.ry;
    const bool valid = std::isfinite(lx) && std::isfinite(ly) && std::isfinite(rx) && std::isfinite(ry);
    const auto index = static_cast<std::size_t>(source);
    if (index >= inputs_.size()) return;
    auto &sample = inputs_[index];
    sample.ns = now; sample.invalid = !valid;
    sample.active = !valid || std::abs(lx) > static_cast<float>(deadband_) ||
      std::abs(ly) > static_cast<float>(deadband_) || std::abs(rx) > static_cast<float>(deadband_) ||
      std::abs(ry) > static_cast<float>(deadband_) || input.keys;
    tick(now);
  }
  void tick(std::int64_t now)
  {
    // A handheld message grants priority only for its bounded input lifetime.
    // No messages (including a disconnected idle handheld) must not block auto.
    // Keep sources independent: high-rate neutral LowState packets must never
    // erase a fresh active WirelessController sample (or vice versa).
    remote_active_ = false;
    bool invalid = false;
    for (const auto &sample : inputs_) {
      if (sampleFresh(sample, now) && sample.active) {
        remote_active_ = true;
        invalid = invalid || sample.invalid;
      }
    }
    if (!fusion_) return;
    if (remote_active_) latch(invalid ? GateReason::InvalidRemote : GateReason::Manual, now);
    else release();
  }
  void pause() {paused_ = true;}
  bool resume(std::int64_t now)
  {
    tick(now);
    if (fusion_ && (remote_active_ || manual_cancel_pending_)) return false;
    paused_ = false;
    ++epoch_;
    reason_ = GateReason::Ready;
    return true;
  }
  bool acknowledgeManualCancellation(std::uint64_t takeover_id, std::int64_t now)
  {
    tick(now);
    if (takeover_id == 0 || takeover_id != manual_takeover_id_) return false;
    manual_cancel_pending_ = false;
    return true;
  }
  bool accept(const IpcCommand &p, std::int64_t now)
  {
    tick(now);
    return validIpcCommand(p) && p.kind == IpcKind::Command && !p.keys && ready(now);
  }
  bool ready(std::int64_t) const
  {return !paused_ && (!fusion_ || (!latched_ && !remote_active_ && !manual_cancel_pending_));}
  bool fresh(std::int64_t now) const
  {
    for (const auto &sample : inputs_) if (sampleFresh(sample, now)) return true;
    return false;
  }
  std::uint64_t epoch() const {return epoch_;}
  IpcStatus status(std::int64_t now, std::uint64_t reply = 0, bool accepted = false)
  {
    tick(now);
    IpcStatus out;
    out.boot_id = boot_id_; out.control_epoch = epoch_; out.reply_sequence = reply;
    out.manual_takeover_id = manual_takeover_id_; out.monotonic_ns = now;
    out.flags = (fusion_ ? Fusion : 0U) | (latched_ ? ManualLatched : 0U) |
      (remote_active_ ? RemoteActive : 0U) | (fresh(now) ? RemoteFresh : 0U) |
      (ready(now) ? Ready : 0U) | (accepted ? OperationAccepted : 0U) | (paused_ ? Paused : 0U) |
      ManualCancelSupported | (manual_cancel_pending_ ? ManualCancelPending : 0U);
    out.reason = reason_;
    if (!latched_) {
      if (paused_) out.reason = GateReason::Paused;
      else if (manual_cancel_pending_) out.reason = GateReason::AwaitingManualCancellation;
    }
    return out;
  }
private:
  struct RemoteSample {std::int64_t ns{0}; bool active{false}, invalid{false};};
  bool sampleFresh(const RemoteSample &sample, std::int64_t now) const
  {return sample.ns > 0 && now >= sample.ns && now - sample.ns <= remote_timeout_ns_;}
  void release()
  {
    // Epoch remains diagnostic; command admission does not compare it.
    if (latched_) {latched_ = false; ++epoch_;}
    reason_ = GateReason::Ready;
  }
  void latch(GateReason reason, std::int64_t now)
  {
    if (!latched_) {
      latched_ = true;
      ++epoch_;
      manual_takeover_id_ = std::max(manual_takeover_id_ + 1, static_cast<std::uint64_t>(now));
      manual_cancel_pending_ = true;
    }
    reason_ = reason;
  }
  std::uint64_t boot_id_, epoch_;
  bool fusion_, latched_{false}, remote_active_{false}, paused_{false};
  bool manual_cancel_pending_{false};
  std::uint64_t manual_takeover_id_{0};
  double deadband_;
  std::int64_t remote_timeout_ns_;
  GateReason reason_{GateReason::Ready};
  std::array<RemoteSample, static_cast<std::size_t>(RemoteSource::Count)> inputs_{};
};
}  // namespace navigation_bridge
