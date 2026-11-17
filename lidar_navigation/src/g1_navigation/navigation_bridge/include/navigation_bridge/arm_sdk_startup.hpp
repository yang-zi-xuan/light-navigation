#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace navigation_bridge::arm {

inline constexpr const char *kNativePdMarker = "native-pd-v1\n";
inline constexpr double kNativeStableS = 25.0;
inline constexpr double kNativeReferenceQDrift = 0.01;
inline constexpr double kNativeReferenceDqDrift = 0.05;
inline constexpr double kNativeReferenceTauDrift = 0.1;
inline constexpr double kNativeReferenceGainDrift = 1e-4;

enum class ArmMarkerKind {Missing, Legacy, NativePd, Unknown};
enum class ArmStartupAction {Serve, LegacyRecovery, ZeroWeightRelease, Refuse};

struct ArmStartupPlan {
  ArmStartupAction action{ArmStartupAction::Refuse};
  const char *reason{"operator handback required"};
};

inline bool legacyWalkingFsm(int fsm) {return fsm == 500 || fsm == 501 || fsm == 801;}

// A native-PD predecessor must never enter Recovery::recover(), which takes
// ownership at weight one. An unreadable/unknown marker is not a legacy marker.
inline ArmStartupPlan armStartupPlan(ArmMarkerKind marker, bool release_only,
                                    bool fsm_query_ok, int fsm) {
  if (!release_only && marker == ArmMarkerKind::Missing)
    return {ArmStartupAction::Serve, ""};
  if (release_only && (marker == ArmMarkerKind::NativePd || (fsm_query_ok && fsm == 802)))
    return {ArmStartupAction::ZeroWeightRelease, "zero-weight publication only; hardware handback is not confirmed"};
  if (marker == ArmMarkerKind::NativePd)
    return {ArmStartupAction::Refuse, "native-PD predecessor: operator handback required"};
  if (marker == ArmMarkerKind::Unknown)
    return {ArmStartupAction::Refuse, "unknown or unreadable arm marker: operator handback required"};
  if (!fsm_query_ok)
    return {ArmStartupAction::Refuse, "official FSM query failed: operator handback required"};
  if (fsm == 802)
    return {ArmStartupAction::Refuse, "FSM 802 predecessor: operator handback required"};
  if (!legacyWalkingFsm(fsm))
    return {ArmStartupAction::Refuse, "official FSM is not a legacy Walking state: operator handback required"};
  return {ArmStartupAction::LegacyRecovery, ""};
}

// SDK-independent header/mode check. Numeric/range/freshness checks for the
// native q/dq/kp/kd/tau arrays are performed by the arm core.
inline bool validNativeArmFrame(bool crc_ok, bool lowstate_seen,
                                std::uint8_t command_pr, std::uint8_t command_machine,
                                std::uint8_t state_pr, std::uint8_t state_machine,
                                const std::array<std::uint8_t, 17> &modes) {
  if (!crc_ok || !lowstate_seen || command_pr != state_pr || command_machine != state_machine)
    return false;
  for (const auto mode : modes) if (mode != 1) return false;
  return true;
}

inline bool legacyRecoveryAllowed(bool fsm_query_ok, int fsm, bool observed_conflict) {
  return fsm_query_ok && legacyWalkingFsm(fsm) && !observed_conflict;
}

inline bool validArmProbeOfficialState(const std::string &mode, int fsm, int fsm_mode,
                                      int mode_code, int fsm_code, int fsm_mode_code) {
  return mode_code == 0 && fsm_code == 0 && fsm_mode_code == 0 &&
    mode == "ai" && fsm == 802 && fsm_mode == 0;
}
inline int armProbeMinimumFrames(int requested) {return requested < 12 ? 12 : requested;}

// Only native qualification uses this clock; legacy Walking observations keep
// their original arrival-time behavior. Duplicate/backwards packets never
// refresh its timestamp, including after a previously valid packet.
class NativeBodyClock {
public:
  bool accept(std::uint32_t tick, std::int64_t now) {
    const std::uint32_t delta = tick - tick_;
    if (seen_ && (delta == 0 || delta >= 0x80000000U)) return false;
    seen_ = true; tick_ = tick; stamp_ns_ = now;return true;
  }
  std::int64_t stampNs() const {return stamp_ns_;}
private:
  bool seen_{false};std::uint32_t tick_{0};std::int64_t stamp_ns_{0};
};

struct ArmProbeLowStateSnapshot {
  bool seen{false};std::int64_t stamp_ns{0};std::uint32_t tick{0};
  std::uint8_t mode_pr{0}, mode_machine{0};
  std::array<double, 17> q{};std::array<double, 12> leg_q{};
};

// Probe-only observation cache. CRC is checked before advancing its separate
// tick clock; neither bad packets nor duplicates can refresh any cached field
// or its age. All fields used for a probe frame come from one accepted sample.
class ArmProbeLowState {
public:
  bool accept(ArmProbeLowStateSnapshot sample, bool crc_ok, std::int64_t now) {
    ++received_;last_crc_ok_ = crc_ok;last_tick_accepted_ = false;
    if (!crc_ok) {++crc_rejected_;return false;}
    if (!clock_.accept(sample.tick, now)) {++tick_rejected_;return false;}
    sample.seen = true;sample.stamp_ns = now;snapshot_ = sample;
    ++accepted_;last_tick_accepted_ = true;return true;
  }
  bool fresh(std::int64_t now) const {
    return snapshot_.seen && now >= snapshot_.stamp_ns && now - snapshot_.stamp_ns <= 100000000LL;
  }
  std::int64_t ageNs(std::int64_t now) const {
    return snapshot_.seen && now >= snapshot_.stamp_ns ? now - snapshot_.stamp_ns : -1;
  }
  const ArmProbeLowStateSnapshot &snapshot() const {return snapshot_;}
  bool lastCrcOk() const {return last_crc_ok_;}
  bool lastTickAccepted() const {return last_tick_accepted_;}
  std::uint64_t received() const {return received_;}
  std::uint64_t accepted() const {return accepted_;}
  std::uint64_t crcRejected() const {return crc_rejected_;}
  std::uint64_t tickRejected() const {return tick_rejected_;}
private:
  NativeBodyClock clock_;ArmProbeLowStateSnapshot snapshot_;
  bool last_crc_ok_{false}, last_tick_accepted_{false};
  std::uint64_t received_{0}, accepted_{0}, crc_rejected_{0}, tick_rejected_{0};
};

struct NativeStabilitySample {
  bool reference_valid{false}, body_valid{false};
  std::int64_t reference_ns{0}, body_ns{0};
  std::array<double, 17> q{}, dq{}, kp{}, kd{}, tau{}, measured_q{}, measured_dq{}, tau_est{};
  std::array<double, 12> leg_q{}, leg_dq{};
  std::array<double, 3> rpy{}, gyro{};
};

// A window is relative to its first complete valid observation, never to the
// previous frame. Slow drift therefore cannot accumulate unnoticed. Receipt
// timestamps establish a local <=5ms pairing, not synchronized writer clocks.
class NativeReferenceStability {
public:
  NativeReferenceStability(const std::array<double, 17> &kp_caps,
                           const std::array<double, 17> &kd_caps)
  : kp_caps_(kp_caps), kd_caps_(kd_caps) {}
  std::int64_t observe(std::int64_t now, const NativeStabilitySample &sample) {
    const bool gap = started_ && (now < last_observation_ns_ || now - last_observation_ns_ > 100000000LL);
    last_observation_ns_ = now;
    if (!usable(now, sample)) {started_ = false;return 0;}
    if (gap) started_ = false;
    if (!started_ || changed(sample)) {baseline_ = sample;window_ns_ = now;started_ = true;return 0;}
    return now - window_ns_;
  }
private:
  bool usable(std::int64_t now, const NativeStabilitySample &s) const {
    if (!s.reference_valid || !s.body_valid || s.reference_ns > now || s.body_ns > now ||
        now - s.reference_ns > 100000000LL || now - s.body_ns > 100000000LL ||
        std::abs(s.reference_ns - s.body_ns) > 5000000LL) return false;
    for (std::size_t i = 0; i < s.q.size(); ++i) {
      for (const double value : {s.q[i], s.dq[i], s.kp[i], s.kd[i], s.tau[i],
                                s.measured_q[i], s.measured_dq[i], s.tau_est[i]})
        if (!std::isfinite(value)) return false;
      if (std::abs(s.q[i]) > 6.3 || std::abs(s.measured_q[i]) > 6.3 ||
          std::abs(s.measured_dq[i]) > 0.15 || s.kp[i] <= 0 || s.kp[i] > kp_caps_[i] ||
          s.kd[i] <= 0 || s.kd[i] > kd_caps_[i]) return false;
      const double limit = i >= 3 && (i - 3) % 7 >= 4 ? 3.0 : 5.0;
      const double ff = s.tau[i] + s.kp[i] * (s.q[i] - s.measured_q[i]) + s.kd[i] * s.dq[i];
      const double predicted = ff - s.kd[i] * s.measured_dq[i];
      if (!std::isfinite(ff) || std::abs(ff) > limit || !std::isfinite(predicted) ||
          std::abs(predicted) > limit || std::abs(predicted - s.tau_est[i]) > 0.5) return false;
    }
    for (std::size_t i = 0; i < s.leg_q.size(); ++i)
      if (!std::isfinite(s.leg_q[i]) || !std::isfinite(s.leg_dq[i]) || std::abs(s.leg_dq[i]) > 0.15)
        return false;
    double gyro_squared = 0;
    for (std::size_t i = 0; i < s.rpy.size(); ++i) {
      if (!std::isfinite(s.rpy[i]) || !std::isfinite(s.gyro[i])) return false;
      gyro_squared += s.gyro[i] * s.gyro[i];
    }
    return std::abs(s.rpy[0]) <= 0.3 && std::abs(s.rpy[1]) <= 0.3 &&
      std::isfinite(gyro_squared) && gyro_squared <= 0.35 * 0.35;
  }
  bool changed(const NativeStabilitySample &s) const {
    for (std::size_t i = 0; i < s.q.size(); ++i)
      if (std::abs(s.q[i] - baseline_.q[i]) > kNativeReferenceQDrift ||
          std::abs(s.dq[i] - baseline_.dq[i]) > kNativeReferenceDqDrift ||
          std::abs(s.tau[i] - baseline_.tau[i]) > kNativeReferenceTauDrift ||
          std::abs(s.kp[i] - baseline_.kp[i]) > kNativeReferenceGainDrift ||
          std::abs(s.kd[i] - baseline_.kd[i]) > kNativeReferenceGainDrift ||
          std::abs(s.measured_q[i] - baseline_.measured_q[i]) > 0.03) return true;
    for (std::size_t i = 0; i < s.leg_q.size(); ++i)
      if (std::abs(s.leg_q[i] - baseline_.leg_q[i]) > 0.03) return true;
    constexpr double pi = 3.14159265358979323846;
    for (std::size_t i = 0; i < 2; ++i)
      if (std::abs(std::remainder(s.rpy[i] - baseline_.rpy[i], 2 * pi)) > 0.02) return true;
    return false;
  }
  std::array<double, 17> kp_caps_, kd_caps_;
  NativeStabilitySample baseline_;
  std::int64_t window_ns_{0}, last_observation_ns_{0};bool started_{false};
};

// Sticky publication evidence for a native session. A failed nonzero or zero
// write cannot be erased by later successes. It never authorizes more motion.
class NativeHandbackEvidence {
public:
  void wrote(std::int64_t now, double weight, bool success) {
    if (!success) failed_ = true;
    if (weight != 0.0 || !success) return;
    if (zero_successes_ == 0) first_zero_ns_ = now;
    last_zero_ns_ = now;++zero_successes_;
  }
  bool confirmed() const {
    return !failed_ && zero_successes_ >= 10 && last_zero_ns_ - first_zero_ns_ >= 220000000LL;
  }
  bool failed() const {return failed_;}
private:
  bool failed_{false};int zero_successes_{0};std::int64_t first_zero_ns_{0}, last_zero_ns_{0};
};

// A direct handback emits only zero-weight frames. Requiring a fresh LowState
// for each frame prevents filling q from a stale/absent observation. Successful
// DDS writes are publication evidence, not an acknowledgement from the robot.
class ZeroWeightRelease {
public:
  struct Step {bool publish{false};double weight{0.0};};
  explicit ZeroWeightRelease(std::int64_t started_ns, std::int64_t timeout_ns = 2000000000LL,
                             int minimum_successes = 10)
  : started_ns_(started_ns), timeout_ns_(timeout_ns), minimum_successes_(minimum_successes < 10 ? 10 : minimum_successes) {}

  Step next(std::int64_t now, bool fresh_state) {
    if (done_ || failed_) return {};
    if (now < started_ns_ || now - started_ns_ >= timeout_ns_) {
      fail("zero-weight handback timed out; marker retained"); return {};
    }
    if (!fresh_state) {
      if (successes_ != 0) fail("LowState lost during zero-weight handback; marker retained");
      return {};
    }
    return {true, 0.0};
  }

  void wrote(std::int64_t now, bool success) {
    if (done_ || failed_) return;
    if (!success) {fail("zero-weight publication failed; marker retained"); return;}
    if (successes_ == 0) first_success_ns_ = now;
    last_success_ns_ = now;
    ++successes_;
    if (successes_ >= minimum_successes_ && now - first_success_ns_ >= 220000000LL) done_ = true;
  }
  bool done() const {return done_;}
  bool failed() const {return failed_;}
  int successes() const {return successes_;}
  std::int64_t publicationSpanNs() const {return successes_ > 0 ? last_success_ns_ - first_success_ns_ : 0;}
  const char *error() const {return error_;}
private:
  void fail(const char *message) {failed_ = true;error_ = message;}
  std::int64_t started_ns_, timeout_ns_, first_success_ns_{0}, last_success_ns_{0};
  int minimum_successes_, successes_{0};
  bool done_{false}, failed_{false};
  const char *error_{""};
};

}  // namespace navigation_bridge::arm
