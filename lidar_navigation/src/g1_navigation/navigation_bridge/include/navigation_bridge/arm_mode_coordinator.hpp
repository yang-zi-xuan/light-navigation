#pragma once

#include "navigation_bridge/loco_sink.hpp"

namespace navigation_bridge
{
// Serialized by the SDK outlet lock. The worker runs any requested RPC once
// outside that lock; telemetry received while the RPC is in flight remains live.
class ArmModeCoordinator
{
public:
  explicit ArmModeCoordinator(bool automatic, std::int64_t velocity_duration_ns)
  : automatic_(automatic), velocity_duration_ns_(velocity_duration_ns) {}

  bool inhibited() const {return phase_ != ArmModePhase::Idle;}
  std::uint16_t state() const
  {
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(failure_) << 8U) |
           static_cast<std::uint8_t>(phase_);
  }

  void observe(const LocoObservation &observation, std::int64_t now)
  {
    const auto previous_sample_ns = mode_sample_ns_;
    if (!modeFresh(now)) regular_recovery_samples_ = 0;
    mode_sample_ns_ = observation.fresh ? now : 0;
    const bool official = observation.fresh && observation.mode_name == "ai";
    regular_arm_mode_ = official && observation.walking &&
      isRegularArmOperatingMode(observation.fsm_id, observation.fsm_mode);
    const bool walk_run = official && isWalkRunOperatingMode(observation.fsm_id, observation.fsm_mode) &&
      (observation.walking || observation.state == ControllerState::ArmsOnly);
    // Reservations, mode writes and restoration confirmations require submode zero.
    observed_id_ = observation.fsm_mode == 0 && (regular_arm_mode_ || walk_run) ? observation.fsm_id : 0;
    if (ready() && !regular_arm_mode_)
      fail(observation.fresh ? ArmModeFailure::UnexpectedMode : ArmModeFailure::ReadbackTimeout);
    if (phase_ == ArmModePhase::Failed) {
      if (observed_id_ != kRegular) regular_recovery_samples_ = 0;
      else if (now > previous_sample_ns && regular_recovery_samples_ < 2) ++regular_recovery_samples_;
    }
    if (!target_ || observed_id_ != target_) {
      target_samples_ = 0;
    } else if (mode_sample_ns_ > confirm_after_ns_ && target_samples_ < 2) {
      ++target_samples_;
    }
  }

  void bodySample(std::optional<bool> stationary, std::int64_t now, bool imu_stable)
  {
    if (!stationary.value_or(false)) {
      still_since_ns_ = 0;
    } else if (!still_since_ns_ || !bodyFresh(now)) {
      still_since_ns_ = now;
    }
    body_sample_ns_ = stationary.has_value() ? now : 0;
    imu_stable_ = imu_stable;
  }

  // The pelvis observer validates the motion window before reporting stationary.
  void pelvisSample(bool stationary, std::int64_t now)
  {stationary_pelvis_ns_ = stationary ? now : 0;}

  bool ready() const {return phase_ == ArmModePhase::Ready;}
  bool owns(std::uint64_t owner) const {return owner && owner == owner_;}

  void armActivity(const IpcCommand &packet, std::int64_t now)
  {
    if (packet.kind != IpcKind::Status || !packet.reserved2 ||
        packet.sequence <= arm_report_ns_ || packet.sequence > static_cast<std::uint64_t>(now)) return;
    arm_report_ns_ = packet.sequence;
    arm_controlling_ = packet.reserved2 == static_cast<std::uint16_t>(ArmActivity::Controlling);
  }

  bool permitsStep(std::uint64_t owner, std::int64_t now, bool safe) const
  {
    return safe && owns(owner) && ready() && regular_arm_mode_ && modeFresh(now) && bodyFresh(now) &&
      arm_controlling_ && arm_report_ns_ > static_cast<std::uint64_t>(reserved_ns_) &&
      static_cast<std::uint64_t>(now) - arm_report_ns_ <= kBodyFreshNs;
  }

  void requireRecovery() {fail(ArmModeFailure::Unsafe);}

  // Handback and operator recovery must observe a standing dwell after the
  // last possible velocity, including a timed-out SetVelocity or stop RPC.
  void stepRpcComplete(std::int64_t now, bool stop, bool confirmed)
  {
    step_expiry_ns_ = stop && confirmed ? now : now + velocity_duration_ns_;
    if (stop && !confirmed && phase_ != ArmModePhase::Failed) requireRecovery();
  }

  // An operator may resume the observed mode once the arm is back and the
  // robot is still. Recovery never writes the motion mode.
  bool resume(std::int64_t now, bool remote_neutral, bool arm_idle, bool step_active = false)
  {
    if (phase_ != ArmModePhase::Failed || !remote_neutral || !arm_idle || step_active ||
        !modeFresh(now) || !observed_id_ || !standingForHandoff(now, step_expiry_ns_)) return false;
    if (regularArmOnly() && regular_recovery_samples_ < 2) return false;
    finish(false);
    failure_ = ArmModeFailure::None;
    return true;
  }

  // Poll on status requests as well as on the worker, so a delayed RPC cannot
  // extend the lifetime of arm permission after feedback or the handheld is lost.
  void watch(std::int64_t now, bool safe)
  {
    if (!inhibited() || phase_ == ArmModePhase::Failed) return;
    if (!safe) {
      fail(ArmModeFailure::Unsafe);
    } else if (ready() && (!modeFresh(now) || !bodyFresh(now))) {
      fail(ArmModeFailure::TelemetryTimeout);
    } else if (!ready() && now >= deadline_ns_) {
      fail(requested_ ? ArmModeFailure::ReadbackTimeout : ArmModeFailure::TelemetryTimeout);
    }
  }

  bool command(IpcKind kind, std::uint64_t owner, std::int64_t now, bool safe, bool arm_idle)
  {
    watch(now, safe);
    if (!owner) return false;
    if (kind == IpcKind::ArmReserve) {
      if (owner == owner_ && phase_ == ArmModePhase::Reserved) return true;
      if (inhibited()) return false;
      failure_ = ArmModeFailure::None;
      if (!safe || !arm_idle) {failure_ = ArmModeFailure::Unsafe; return false;}
      if (!modeFresh(now)) {failure_ = ArmModeFailure::ReadbackTimeout; return false;}
      if (!observed_id_) {failure_ = ArmModeFailure::UnsupportedMode; return false;}
      if (observed_id_ == kWalkRunFsmId && !automatic_) {failure_ = ArmModeFailure::Disabled; return false;}
      owner_ = owner;
      finished_owner_ = 0;
      source_ = observed_id_;
      reserved_ns_ = now;
      handoff_started_ = false;
      phase_ = ArmModePhase::Reserved;
      deadline_ns_ = now + kReserveTimeoutNs;
      return true;
    }
    if (kind == IpcKind::ArmFinish && !inhibited()) return owner == finished_owner_;
    if (owner != owner_) return false;
    if (kind == IpcKind::ArmAbort) {
      if (!handoff_started_ && arm_idle) {
        finish(false);
        failure_ = ArmModeFailure::Aborted;
      } else if (phase_ != ArmModePhase::Failed) {
        fail(ArmModeFailure::Aborted);
      }
      return true;
    }
    if (kind == IpcKind::ArmEnter) {
      if (phase_ == ArmModePhase::Entering || ready()) return true;
      if (phase_ != ArmModePhase::Reserved || !arm_idle) return false;
      begin(ArmModePhase::Entering, kRegular, now);
      return true;
    }
    if (kind == IpcKind::ArmFinish) {
      if (phase_ == ArmModePhase::Restoring) return true;
      if (!ready() || !arm_idle) return false;
      begin(ArmModePhase::Restoring, source_, now);
      return true;
    }
    return false;
  }

  // A callback supplies advancing, CRC-checked body samples. A full dwell
  // after the last possible non-neutral velocity expires is required before
  // writing the FSM. Both readbacks must follow the command/SDK response.
  int advance(std::int64_t now, bool safe, bool arm_idle, bool step_active = false)
  {
    watch(now, safe);
    if (ready()) {
      if (!arm_idle) arm_activity_ns_ = now;
      else if (now - arm_activity_ns_ >= kUnclaimedNs) fail(ArmModeFailure::Aborted);
      return 0;
    }
    if (phase_ != ArmModePhase::Entering && phase_ != ArmModePhase::Restoring) return 0;
    if (step_active) return 0;
    if (!arm_idle) {fail(ArmModeFailure::Unsafe); return 0;}
    if (!modeFresh(now) || mode_sample_ns_ <= confirm_after_ns_) return 0;
    // The handback can precede the official controller's return from 501/1 to 501/0.
    if (phase_ == ArmModePhase::Restoring && regular_arm_mode_ && !observed_id_) return 0;
    const int from = phase_ == ArmModePhase::Entering ? source_ : kRegular;
    if (observed_id_ != from && observed_id_ != target_) {
      fail(ArmModeFailure::UnexpectedMode);
      return 0;
    }
    if (!requested_ && observed_id_ != from) {
      fail(ArmModeFailure::UnexpectedMode);
      return 0;
    }
    const auto still_after_ns = std::max({confirm_after_ns_, step_expiry_ns_, reserved_ns_ + velocity_duration_ns_});
    if (!standingForHandoff(now, still_after_ns)) return 0;
    if (observed_id_ == target_) {
      if (target_samples_ < 2) return 0;
      if (phase_ == ArmModePhase::Entering) {
        handoff_started_ = true;
        arm_activity_ns_ = now;
        phase_ = ArmModePhase::Ready;
      } else {
        finish(true);
      }
    } else if (!requested_ && mode_sample_ns_ == now) {
      requested_ = true;
      handoff_started_ = true;
      return target_;
    }
    return 0;
  }

  void complete(int code, std::int64_t now)
  {
    if (phase_ != ArmModePhase::Entering && phase_ != ArmModePhase::Restoring) return;
    if (code) {
      fail(ArmModeFailure::Refused);
    } else {
      confirm_after_ns_ = now;
      target_samples_ = 0;
    }
  }

  bool permitWrite(std::int64_t now, bool safe, bool arm_idle)
  {
    watch(now, safe);
    if (phase_ != ArmModePhase::Entering && phase_ != ArmModePhase::Restoring) return false;
    if (!arm_idle || !modeFresh(now) || !bodyFresh(now) || !still_since_ns_) {
      fail(ArmModeFailure::Unsafe);
      return false;
    }
    return requested_ && observed_id_ == (phase_ == ArmModePhase::Entering ? source_ : kRegular);
  }

private:
  static constexpr int kRegular = 501;
  static constexpr std::int64_t kBodyFreshNs = 100000000;
  static constexpr std::int64_t kModeFreshNs = 1500000000;
  static constexpr std::int64_t kStillDwellNs = 1000000000;
  static constexpr std::int64_t kReserveTimeoutNs = 5000000000;
  static constexpr std::int64_t kTransitionTimeoutNs = 6000000000;
  // An unused reservation or out-of-band handback must remain recoverable
  // even when the tool bridge lost the token. Allow its normal handback ACK.
  static constexpr std::int64_t kUnclaimedNs = 5000000000;

  bool bodyFresh(std::int64_t now) const
  {return body_sample_ns_ && now >= body_sample_ns_ && now - body_sample_ns_ <= kBodyFreshNs;}
  bool modeFresh(std::int64_t now) const
  {return mode_sample_ns_ && now >= mode_sample_ns_ && now - mode_sample_ns_ <= kModeFreshNs;}

  bool regularArmOnly() const
  {
    return owner_ && source_ == kRegular && observed_id_ == kRegular &&
           !requested_ && step_expiry_ns_ < reserved_ns_;
  }

  bool standingForHandoff(std::int64_t now, std::int64_t dwell_after_ns) const
  {
    if (!bodyFresh(now)) return false;
    if (regularArmOnly()) {
      // Balance corrections can rotate an ankle while the base stays in place.
      // Ordinary navigation commands issued before the reservation must have expired.
      return imu_stable_ && stationary_pelvis_ns_ && now >= stationary_pelvis_ns_ &&
             now - stationary_pelvis_ns_ <= kBodyFreshNs &&
             now >= std::max(dwell_after_ns, reserved_ns_ + velocity_duration_ns_);
    }
    return still_since_ns_ && now - std::max(still_since_ns_, dwell_after_ns) >= kStillDwellNs;
  }

  void begin(ArmModePhase phase, int target, std::int64_t now)
  {
    phase_ = phase;
    target_ = target;
    requested_ = false;
    target_samples_ = 0;
    deadline_ns_ = now + kTransitionTimeoutNs;
    confirm_after_ns_ = now;
  }
  void fail(ArmModeFailure failure)
  {
    phase_ = ArmModePhase::Failed;
    failure_ = failure;
    regular_recovery_samples_ = 0;
  }
  void finish(bool completed)
  {
    phase_ = ArmModePhase::Idle;
    finished_owner_ = completed ? owner_ : 0;
    owner_ = 0;
    target_ = 0;
  }

  bool automatic_;
  std::int64_t velocity_duration_ns_;
  ArmModePhase phase_{ArmModePhase::Idle};
  ArmModeFailure failure_{ArmModeFailure::None};
  std::uint64_t owner_{0}, finished_owner_{0};
  int source_{0}, target_{0}, observed_id_{0}, target_samples_{0};
  std::int64_t mode_sample_ns_{0}, body_sample_ns_{0}, still_since_ns_{0}, reserved_ns_{0};
  std::int64_t stationary_pelvis_ns_{0};
  int regular_recovery_samples_{0};
  bool imu_stable_{false};
  std::int64_t deadline_ns_{0}, confirm_after_ns_{0};
  std::int64_t arm_activity_ns_{0}, step_expiry_ns_{0};
  std::uint64_t arm_report_ns_{0};
  bool arm_controlling_{false};
  bool requested_{false}, handoff_started_{false}, regular_arm_mode_{false};
};
}  // namespace navigation_bridge
