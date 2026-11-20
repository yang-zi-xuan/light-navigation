#pragma once

#include "navigation_bridge/loco_sink.hpp"

namespace navigation_bridge
{
// One body-relative adjustment on an existing arm reservation. All methods
// run under the outlet lock. The worker performs the bounded SDK RPC outside it.
class ArmStep
{
public:
  static constexpr double kLinearSpeedMps = 0.2;
  static constexpr double kTurnSpeedDegS = 20.0;
  // The IPC bounds are 0.10 m and 10 degrees. One finite SDK command covers
  // the complete adjustment, including the hardware timeout if this process dies.
  static constexpr double kMaxCommandSeconds = 0.5;
  struct Command {LocoVelocity velocity; float duration_s; bool stop;};

  std::uint64_t owner() const {return owner_;}
  bool active() const {return phase_ == Phase::Moving || phase_ == Phase::Stopping;}

  // Return the receipt only for this operation. A repeated start never extends it.
  std::uint32_t request(const IpcCommand &p, std::int64_t now, bool permitted)
  {
    const auto owner = armModeOwner(p);
    if (p.sequence == cancelled_id_ && owner == cancelled_owner_) return ArmStepInterrupted;
    if (p.sequence == id_ && owner == owner_) {
      if (p.kind == IpcKind::ArmStep &&
          (p.lx != forward_ || p.ly != left_ || p.rx != turn_deg_)) return 0;
      if (p.kind == IpcKind::ArmStepCancel) interrupt();
      if (p.kind == IpcKind::ArmStepStatus && permitted && phase_ == Phase::Moving) heartbeat_ns_ = now;
      return receipt();
    }
    if (!permitted || p.sequence <= high_water_ || p.sequence > static_cast<std::uint64_t>(now) ||
        p.kind == IpcKind::ArmStepStatus) return 0;
    if (p.kind == IpcKind::ArmStepCancel) {
      high_water_ = p.sequence; // a delayed start must not run, even if another step is stopping
      cancelled_id_ = p.sequence; cancelled_owner_ = owner;
      return ArmStepInterrupted;
    }
    if (active() || static_cast<std::uint64_t>(now) - p.sequence > kStartFreshNs) return 0;
    high_water_ = id_ = p.sequence; owner_ = owner;
    forward_ = p.lx; left_ = p.ly; turn_deg_ = p.rx;
    const double seconds = std::max(std::hypot(double(forward_), double(left_)) / kLinearSpeedMps,
                                    std::abs(double(turn_deg_)) / kTurnSpeedDegS);
    velocity_ = {static_cast<float>(forward_ / seconds), static_cast<float>(left_ / seconds),
                 static_cast<float>(turn_deg_ * 0.017453292519943295 / seconds)};
    duration_ns_ = std::max<std::int64_t>(1, std::llround(seconds * 1e9));
    heartbeat_ns_ = now; finish_ns_ = 0;
    deadline_ns_ = now + kMaxStepNs; dispatched_ = false; interrupted_ = false; stop_unconfirmed_ = false;
    phase_ = Phase::Moving;
    return receipt();
  }

  void watch(std::int64_t now, bool permitted)
  {
    if (active() && (!permitted || now - heartbeat_ns_ >= kHeartbeatNs || now >= deadline_ns_)) interrupt();
  }

  void interrupt()
  {
    if (!active()) return;
    interrupted_ = true;
    phase_ = dispatched_ ? Phase::Stopping : Phase::Interrupted;
  }

  std::optional<Command> next(std::int64_t now)
  {
    if (!active()) return std::nullopt;
    if (phase_ == Phase::Moving) {
      if (!dispatched_) {
        // Send once and let the official controller hold the velocity continuously.
        // Start the local timer at dispatch; an RPC reply or a repeated request
        // must never restart or extend the adjustment.
        dispatched_ = true;
        finish_ns_ = now + duration_ns_;
        return Command{velocity_, static_cast<float>(duration_ns_ * 1e-9), false};
      }
      if (now < finish_ns_) return std::nullopt;
      phase_ = Phase::Stopping;
    }
    return Command{{}, 0.2F, true};
  }

  // The single worker calls this after each RPC, including a refused one.
  void complete(const Command &command, int code, std::int64_t /*now*/)
  {
    if (command.stop) {
      stop_unconfirmed_ = code != 0;
      phase_ = (code == 0 && !interrupted_) ? Phase::Finished : Phase::Interrupted;
    } else if (code) {
      interrupt();
    }
  }

private:
  enum class Phase {Idle, Moving, Stopping, Finished, Interrupted};
  std::uint32_t receipt() const
  {
    if (active()) return ArmStepActive;
    if (stop_unconfirmed_) return ArmStepInterrupted | ArmStepStopUnconfirmed;
    return phase_ == Phase::Finished ? ArmStepFinished : ArmStepInterrupted;
  }

  static constexpr std::int64_t kHeartbeatNs = 500000000, kMaxStepNs = 6000000000;
  static constexpr std::uint64_t kStartFreshNs = 1000000000;
  Phase phase_{Phase::Idle};
  std::uint64_t owner_{0}, id_{0}, high_water_{0}, cancelled_id_{0}, cancelled_owner_{0};
  std::int64_t duration_ns_{0}, finish_ns_{0}, heartbeat_ns_{0}, deadline_ns_{0};
  float forward_{0}, left_{0}, turn_deg_{0};
  LocoVelocity velocity_;
  bool dispatched_{false}, interrupted_{false}, stop_unconfirmed_{false};
};
}  // namespace navigation_bridge
