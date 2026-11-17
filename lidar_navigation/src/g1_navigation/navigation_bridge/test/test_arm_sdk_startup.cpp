#include "navigation_bridge/arm_sdk_startup.hpp"

#include <cassert>
#include <iostream>
#include <limits>

using namespace navigation_bridge::arm;

int main() {
  using Marker = ArmMarkerKind;
  using Action = ArmStartupAction;
  assert(armStartupPlan(Marker::Missing, false, false, 0).action == Action::Serve);
  for (const bool query_ok : {false, true}) {
    for (const int fsm : {0, 500, 501, 801, 802}) {
      assert(armStartupPlan(Marker::NativePd, false, query_ok, fsm).action == Action::Refuse);
      assert(armStartupPlan(Marker::NativePd, true, query_ok, fsm).action == Action::ZeroWeightRelease);
    }
  }
  for (const auto marker : {Marker::Missing, Marker::Legacy, Marker::Unknown}) {
    assert(armStartupPlan(marker, true, true, 802).action == Action::ZeroWeightRelease);
    if (marker != Marker::Missing)
      assert(armStartupPlan(marker, false, true, 802).action == Action::Refuse);
    assert(armStartupPlan(marker, true, false, 500).action == Action::Refuse);
  }
  for (const int fsm : {500, 501, 801}) {
    assert(armStartupPlan(Marker::Legacy, false, true, fsm).action == Action::LegacyRecovery);
    assert(armStartupPlan(Marker::Legacy, true, true, fsm).action == Action::LegacyRecovery);
    assert(armStartupPlan(Marker::Missing, true, true, fsm).action == Action::LegacyRecovery);
    assert(armStartupPlan(Marker::Unknown, false, true, fsm).action == Action::Refuse);
    assert(armStartupPlan(Marker::Unknown, true, true, fsm).action == Action::Refuse);
  }
  for (const int fsm : {0, 1, 4, 803}) {
    assert(armStartupPlan(Marker::Legacy, false, true, fsm).action == Action::Refuse);
    assert(armStartupPlan(Marker::Legacy, true, true, fsm).action == Action::Refuse);
  }
  assert(armStartupPlan(Marker::Legacy, false, false, 802).action == Action::Refuse);
  assert(legacyRecoveryAllowed(true, 500, false));
  assert(!legacyRecoveryAllowed(true, 802, false));
  assert(!legacyRecoveryAllowed(false, 500, false));
  assert(!legacyRecoveryAllowed(true, 500, true));
  assert(validArmProbeOfficialState("ai", 802, 0, 0, 0, 0));
  assert(!validArmProbeOfficialState("ai", 801, 0, 0, 0, 0));
  assert(!validArmProbeOfficialState("ai", 802, 1, 0, 0, 0));
  assert(!validArmProbeOfficialState("normal", 802, 0, 0, 0, 0));
  assert(!validArmProbeOfficialState("ai", 802, 0, 1, 0, 0));
  assert(!validArmProbeOfficialState("ai", 802, 0, 0, -1, 0));
  assert(!validArmProbeOfficialState("ai", 802, 0, 0, 0, -1));
  assert(armProbeMinimumFrames(10) == 12 && armProbeMinimumFrames(12) == 12 && armProbeMinimumFrames(24) == 24);

  NativeBodyClock body_clock;
  assert(body_clock.accept(0xfffffffeU, 10));
  assert(body_clock.accept(0xffffffffU, 20));
  assert(body_clock.accept(0, 30));  // real uint32 wrap
  assert(!body_clock.accept(0, 40) && body_clock.stampNs() == 30);
  assert(!body_clock.accept(0xffffffffU, 50) && body_clock.stampNs() == 30);
  assert(body_clock.accept(1, 60) && body_clock.stampNs() == 60);

  ArmProbeLowState probe_state;
  assert(!probe_state.fresh(1000000000LL) && probe_state.ageNs(1000000000LL) == -1);
  ArmProbeLowStateSnapshot frame;
  frame.tick = 100;frame.mode_pr = 0;frame.mode_machine = 5;frame.q[0] = 1.2;frame.leg_q[0] = 0.3;
  assert(probe_state.accept(frame, true, 1000000000LL));
  auto rejected = frame;rejected.mode_pr = 1;rejected.mode_machine = 9;rejected.q[0] = 5;rejected.leg_q[0] = 4;
  assert(!probe_state.accept(rejected, true, 1020000000LL));  // duplicate tick
  assert(probe_state.lastCrcOk() && !probe_state.lastTickAccepted());
  assert(probe_state.snapshot().stamp_ns == 1000000000LL && probe_state.snapshot().q[0] == 1.2);
  assert(probe_state.snapshot().mode_pr == 0 && probe_state.snapshot().mode_machine == 5);
  assert(probe_state.snapshot().leg_q[0] == 0.3 && probe_state.fresh(1099000000LL));
  rejected.tick = 1000000;
  assert(!probe_state.accept(rejected, false, 1060000000LL));  // bad CRC must not poison tick clock
  assert(!probe_state.lastCrcOk() && !probe_state.lastTickAccepted());
  assert(probe_state.snapshot().stamp_ns == 1000000000LL && probe_state.snapshot().tick == 100);
  assert(probe_state.ageNs(1099000000LL) == 99000000LL && probe_state.fresh(1100000000LL));
  assert(!probe_state.fresh(1100000001LL));
  frame.tick = 101;frame.q[0] = 1.3;frame.leg_q[0] = 0.4;
  assert(probe_state.accept(frame, true, 1110000000LL));
  assert(probe_state.lastTickAccepted() && probe_state.fresh(1110000000LL));
  assert(probe_state.snapshot().stamp_ns == 1110000000LL && probe_state.snapshot().q[0] == 1.3);
  assert(probe_state.snapshot().leg_q[0] == 0.4 && probe_state.snapshot().tick == 101);
  assert(!probe_state.accept(rejected, false, 1120000000LL));
  frame.tick = 102;
  assert(probe_state.accept(frame, true, 1130000000LL));
  frame.tick = 101;
  assert(!probe_state.accept(frame, true, 1140000000LL));
  assert(probe_state.snapshot().tick == 102 && probe_state.snapshot().stamp_ns == 1130000000LL);
  assert(probe_state.received() == 7 && probe_state.accepted() == 3 &&
         probe_state.crcRejected() == 2 && probe_state.tickRejected() == 2);

  std::array<std::uint8_t, 17> modes{};modes.fill(1);
  assert(validNativeArmFrame(true, true, 0, 5, 0, 5, modes));
  assert(!validNativeArmFrame(false, true, 0, 5, 0, 5, modes));
  assert(!validNativeArmFrame(true, false, 0, 5, 0, 5, modes));
  assert(!validNativeArmFrame(true, true, 1, 5, 0, 5, modes));
  assert(!validNativeArmFrame(true, true, 0, 4, 0, 5, modes));
  for (std::size_t i = 0; i < modes.size(); ++i) {
    modes[i] = 0;assert(!validNativeArmFrame(true, true, 0, 5, 0, 5, modes));modes[i] = 1;
  }

  ZeroWeightRelease release(0);
  for (int i = 0; i < 12; ++i) {
    const auto now = static_cast<std::int64_t>(i) * 20000000LL;
    const auto step = release.next(now, true);
    assert(step.publish && step.weight == 0.0);
    release.wrote(now, true);
    assert(release.done() == (i == 11));
  }
  assert(release.successes() == 12 && !release.failed());
  assert(!release.next(240000000LL, true).publish);

  // Passing time cannot replace ten successful publications.
  ZeroWeightRelease too_few(0);
  for (int i = 0; i < 9; ++i) {
    const auto now = static_cast<std::int64_t>(i) * 40000000LL;
    assert(too_few.next(now, true).publish);too_few.wrote(now, true);
    assert(!too_few.done());
  }
  assert(too_few.next(360000000LL, true).publish);too_few.wrote(360000000LL, true);
  assert(too_few.done());

  ZeroWeightRelease blind(0);
  assert(!blind.next(0, false).publish && !blind.failed());
  assert(!blind.next(2000000000LL, false).publish && blind.failed() && !blind.done());
  ZeroWeightRelease lost(0);
  assert(lost.next(0, true).publish);lost.wrote(0, true);
  assert(!lost.next(20000000LL, false).publish && lost.failed() && !lost.done());
  ZeroWeightRelease write_failed(0);
  assert(write_failed.next(0, true).publish);write_failed.wrote(0, false);
  assert(write_failed.failed() && !write_failed.done() && write_failed.successes() == 0);
  assert(!write_failed.next(20000000LL, true).publish);
  ZeroWeightRelease probe_count(0, 4000000000LL, armProbeMinimumFrames(24));
  for (int i = 0; i < 24; ++i) {
    const auto now = i * 20000000LL;const auto step = probe_count.next(now, true);
    assert(step.publish && step.weight == 0.0);probe_count.wrote(now, true);
    assert(probe_count.done() == (i == 23));
  }
  assert(probe_count.successes() == 24 && probe_count.publicationSpanNs() == 460000000LL);

  std::array<double, 17> kp_caps{}, kd_caps{};kp_caps.fill(60);kd_caps.fill(1.5);
  NativeStabilitySample sample;
  sample.reference_valid = true;sample.body_valid = true;sample.kp.fill(10);sample.kd.fill(1);
  const auto stamped = [](NativeStabilitySample s, std::int64_t now) {
    s.reference_ns = now;s.body_ns = now;return s;
  };
  const auto qualify = [&](NativeReferenceStability &tracker, NativeStabilitySample s,
                           std::int64_t start) {
    std::int64_t stable = -1;
    for (int i = 0; i <= 1250; ++i) {
      const auto now = start + static_cast<std::int64_t>(i) * 20000000LL;
      stable = tracker.observe(now, stamped(s, now));
    }
    return stable;
  };
  NativeReferenceStability stable(kp_caps, kd_caps);
  assert(qualify(stable, sample, 1000000000LL) == 25000000000LL);
  // Every field and every axis is compared with the fixed window baseline.
  for (int field = 0; field < 5; ++field) {
    for (std::size_t joint = 0; joint < 17; ++joint) {
      NativeReferenceStability tracker(kp_caps, kd_caps);
      assert(tracker.observe(1000000000LL, stamped(sample, 1000000000LL)) == 0);
      assert(tracker.observe(1020000000LL, stamped(sample, 1020000000LL)) == 20000000LL);
      auto changed = sample;
      if (field == 0) changed.q[joint] += 0.0101;
      if (field == 1) changed.dq[joint] += 0.0501;
      if (field == 2) changed.tau[joint] += 0.1001;
      if (field == 3) changed.kp[joint] += 0.000101;
      if (field == 4) changed.kd[joint] += 0.000101;
      assert(tracker.observe(1040000000LL, stamped(changed, 1040000000LL)) == 0);
    }
  }
  NativeReferenceStability creep(kp_caps, kd_caps);
  auto shifted = sample;
  assert(creep.observe(1000000000LL, stamped(shifted, 1000000000LL)) == 0);
  shifted.q[2] = 0.006;
  assert(creep.observe(1020000000LL, stamped(shifted, 1020000000LL)) == 20000000LL);
  shifted.q[2] = 0.012;
  assert(creep.observe(1040000000LL, stamped(shifted, 1040000000LL)) == 0);

  // Invalid/silent samples, synchronization loss and body guards all restart
  // the complete 25-second window, even after qualification was reached.
  for (int fault = 0; fault < 11; ++fault) {
    NativeReferenceStability tracker(kp_caps, kd_caps);
    assert(qualify(tracker, sample, 1000000000LL) == 25000000000LL);
    auto invalid = stamped(sample, 26020000000LL);
    if (fault == 0) invalid.reference_valid = false;
    if (fault == 1) invalid.body_valid = false;
    if (fault == 2) invalid.body_ns -= 5000001LL;
    if (fault == 3) invalid.reference_ns -= 100000001LL;
    if (fault == 4) invalid.leg_dq[0] = 0.151;
    if (fault == 5) invalid.gyro[2] = 0.351;
    if (fault == 6) invalid.rpy[0] = 0.301;
    if (fault == 7) invalid.measured_dq[16] = 0.151;
    if (fault == 8) invalid.tau_est[5] = 0.501;
    if (fault == 9) invalid.q[0] = std::numeric_limits<double>::quiet_NaN();
    if (fault == 10) invalid.body_ns += 1;
    assert(tracker.observe(26020000000LL, invalid) == 0);
    assert(tracker.observe(26040000000LL, stamped(sample, 26040000000LL)) == 0);
    assert(tracker.observe(26060000000LL, stamped(sample, 26060000000LL)) == 20000000LL);
  }
  NativeReferenceStability observer_gap(kp_caps, kd_caps);
  assert(observer_gap.observe(1000000000LL, stamped(sample, 1000000000LL)) == 0);
  assert(observer_gap.observe(2000000000LL, stamped(sample, 2000000000LL)) == 0);
  NativeReferenceStability skew_boundary(kp_caps, kd_caps);
  auto paired = stamped(sample, 1000000000LL);paired.body_ns -= 5000000LL;
  assert(skew_boundary.observe(1000000000LL, paired) == 0);
  paired = stamped(sample, 1020000000LL);paired.body_ns -= 5000000LL;
  assert(skew_boundary.observe(1020000000LL, paired) == 20000000LL);

  NativeHandbackEvidence evidence;
  evidence.wrote(0, 1.0, true);
  for (int i = 0; i < 12; ++i) evidence.wrote(1000000000LL + i * 20000000LL, 0.0, true);
  assert(evidence.confirmed());
  NativeHandbackEvidence failed_evidence;
  failed_evidence.wrote(0, 0.5, false);
  for (int i = 0; i < 12; ++i) failed_evidence.wrote(1000000000LL + i * 20000000LL, 0.0, true);
  assert(failed_evidence.failed() && !failed_evidence.confirmed());
  NativeHandbackEvidence too_short;
  for (int i = 0; i < 12; ++i) too_short.wrote(i * 1000000LL, 0.0, true);
  assert(!too_short.confirmed());
  std::cout << "arm SDK startup and zero-weight handback tests passed\n";
}
