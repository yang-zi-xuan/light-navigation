#include "navigation_bridge/arm_mode_coordinator.hpp"
#include "navigation_bridge/loco_sink.hpp"
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace navigation_bridge;
namespace
{
int checks = 0;
void check(bool ok, const char *message)
{
  ++checks;
  if (!ok) {std::cerr << message << '\n'; std::exit(1);}
}
bool near(double a, double b) {return std::abs(a - b) < 1e-6;}
struct Sent {float vx, vy, omega, duration;};
struct FakeApi final : LocoApi
{
  std::vector<Sent> sent;
  int polls{0};
  int velocity_code{0}, fsm_code{0}, mode_code{0};
  int fsm_id{500}, fsm_mode{0};
  std::string name{"ai"};
  int setVelocity(float vx, float vy, float omega, float duration_s) override
  {
    sent.push_back({vx, vy, omega, duration_s});
    return velocity_code;
  }
  int fsm(int &id, int &mode) override {id = fsm_id; mode = fsm_mode; return fsm_code;}
  int mode(std::string &out) override {++polls; out = name; return mode_code;}
};
constexpr std::int64_t kMs = 1000000;
OutletAxes axes(float lx, float ly, float rx)
{
  OutletAxes value; value.lx = lx; value.ly = ly; value.rx = rx; return value;
}

LocoObservation observed(int fsm_id, bool fresh = true, int fsm_mode = 0)
{
  const bool walking = fsm_id == 501;
  return {walking, fsm_id, fsm_mode, walking ? ControllerState::Walking : ControllerState::ArmsOnly, "ai", fresh};
}

void testArmMode()
{
  constexpr std::uint64_t owner = 7;
  std::int64_t now = 10000 * kMs;
  ArmModeCoordinator disabled(false, 700 * kMs);
  disabled.observe(observed(802), now);
  check(!disabled.command(IpcKind::ArmReserve, owner, now, true, true) &&
        disabled.state() == 2U << 8U, "unvalidated automatic changes stay disabled");
  disabled.observe(observed(501, true, 1), now);
  check(!disabled.command(IpcKind::ArmReserve, owner, now, true, true),
        "501/1 cannot start a new arm reservation");
  disabled.observe(observed(501), now);
  check(disabled.command(IpcKind::ArmReserve, owner, now, true, true),
        "automatic switching need not be enabled for manually selected regular mode");
  check(!disabled.command(IpcKind::ArmEnter, owner + 1, now, true, true) &&
        disabled.inhibited() && !disabled.ready(), "only the owner can continue an arm reservation");
  check(disabled.command(IpcKind::ArmAbort, owner, now, true, true) &&
        !disabled.inhibited(), "an unused reservation can be cancelled");

  ArmModeCoordinator mode(true, 700 * kMs);
  mode.observe(observed(802), now);
  check(mode.command(IpcKind::ArmReserve, owner, now, true, true), "reserve in exact ai/802/0");
  check(mode.command(IpcKind::ArmEnter, owner, now, true, true), "enter after queue acknowledgement");
  auto step = [&](int fsm, int submode = 0) {
    now += 50 * kMs;
    mode.bodySample(true, now);
    mode.observe(observed(fsm, true, submode), now);
    return mode.advance(now, true, true);
  };
  for (int i = 0; i < 33; ++i)
    check(!step(802), "wait for previous velocity expiry and a standing dwell");
  check(step(802) == 501 && !mode.ready(), "a standing walk-run source requests regular mode once");
  mode.complete(0, now);
  for (int i = 0; i < 19; ++i)
    check(!step(501) && !mode.ready(), "successful RPC alone grants no arm permission");
  check(!step(501) && mode.ready() && mode.inhibited(), "fresh stable regular mode grants arm permission only");
  check(!step(501, 1) && mode.ready() && mode.inhibited(),
        "501/1 keeps an existing arm lease and keeps walking inhibited");
  check(!mode.command(IpcKind::ArmFinish, owner, now, true, false),
        "the native arm marker blocks mode restoration");
  check(mode.command(IpcKind::ArmFinish, owner, now, true, true), "confirmed arm handback requests restoration");
  for (int i = 0; i < 22; ++i)
    check(!step(501, 1) && mode.inhibited() && !mode.ready() &&
          !mode.permitWrite(now, true, true), "restoration waits for 501/0 before writing 802");
  check(step(501) == 802, "request the original mode once");
  mode.complete(0, now);
  for (int i = 0; i < 19; ++i)
    check(!step(802) && mode.inhibited(), "restore result alone cannot reopen navigation");
  check(!step(802) && !mode.inhibited() && mode.state() == 0, "fresh stable walk-run readback completes restoration");

  check(mode.command(IpcKind::ArmReserve, owner, now, true, true) &&
        mode.command(IpcKind::ArmEnter, owner, now, true, true), "a new reservation can begin after handback");
  mode.watch(now, false);
  check(mode.inhibited() && !mode.ready() && mode.state() == ((3U << 8U) | 5U),
        "operator takeover latches a transition fault without issuing a mode write");
  check(!mode.resume(now, false, true) && !mode.resume(now, true, false) &&
        mode.resume(now, true, true) && !mode.inhibited(), "explicit idle, still, verified recovery");

  mode.observe(observed(501, false), now);
  check(!mode.command(IpcKind::ArmReserve, owner, now, true, true), "cached FSM status cannot authorize an arm lease");
  mode.observe(observed(501), now);
  check(mode.command(IpcKind::ArmReserve, owner, now, true, true) &&
        mode.command(IpcKind::ArmEnter, owner, now, true, true), "a fresh manual 501 can reserve");
  for (int i = 0; i < 34; ++i) check(!step(501), "a stationary regular source never writes a mode");
  check(mode.ready(), "verified regular mode arms without an FSM RPC");
  check(!step(501, 1) && mode.ready(), "the existing regular-mode lease tolerates submode one");
  mode.observe(observed(501, false, 1), now);
  check(mode.inhibited() && !mode.ready(), "a failed official readback revokes the arm grant and keeps velocity inhibited");

  check(mode.resume(now + 1, true, true) == false, "recovery cannot use a failed readback");
  mode.observe(observed(501), ++now);
  check(mode.resume(now, true, true), "resume in the verified regular state after external handback");
  check(mode.command(IpcKind::ArmReserve, owner, now, true, true) &&
        mode.command(IpcKind::ArmEnter, owner, now, true, true), "reserve again after recovery");
  for (int i = 0; i < 34; ++i) step(501);
  check(mode.ready(), "a new regular reservation reaches ready");
  for (int i = 0; i < 100; ++i) step(501);
  check(!mode.ready() && mode.inhibited(), "an unused reservation expires without reopening velocity");
  check(mode.resume(now, true, true), "the operator can recover an expired reservation");

  auto engage_regular = [&] {
    check(mode.command(IpcKind::ArmReserve, owner, now, true, true) &&
          mode.command(IpcKind::ArmEnter, owner, now, true, true), "reserve regular mode");
    for (int i = 0; i < 34; ++i) check(!step(501), "501/0 entry needs no mode write");
    check(mode.ready(), "regular arm lease established");
  };
  engage_regular();
  check(!step(501, 2) && !mode.ready() && mode.state() == ((8U << 8U) | 5U),
        "an unknown regular submode immediately revokes the lease");
  mode.observe(observed(501, true, 1), now);
  check(!mode.resume(now, true, true), "501/1 cannot recover a fault or reopen walking");
  mode.observe(observed(501), now);
  check(mode.resume(now, true, true), "501/0 allows operator recovery after handback");

  engage_regular();
  check(mode.command(IpcKind::ArmFinish, owner, now, true, true), "start handback to the same regular mode");
  for (int i = 0; i < 22; ++i)
    check(!step(501, 1) && mode.inhibited() && !mode.ready(), "501/1 never confirms restoration");
  check(!step(501) && mode.inhibited(), "one submode-zero readback cannot reopen walking");
  check(!step(501) && !mode.inhibited(), "two fresh 501/0 readbacks finish regular handback");

  engage_regular();
  check(mode.command(IpcKind::ArmFinish, owner, now, true, true), "start another regular handback");
  for (int i = 0; i < 120; ++i)
    check(!step(501, 1) && mode.inhibited(), "persistent submode one keeps walking inhibited");
  check(mode.state() == ((4U << 8U) | 5U), "unconfirmed same-mode handback reaches its timeout");
}
}

int main()
{
  LocoConfig config;
  config.forward_speed_mps = 0.6; config.backward_speed_mps = 0.4;
  config.lateral_speed_mps = 0.3; config.yaw_speed_rad_s = 0.8;
  check(validLocoConfig(config), "default configuration is valid");
  LocoConfig bad = config; bad.command_duration_s = 0.01;
  check(!validLocoConfig(bad), "a command must outlive the send period");
  bad = config; bad.walking_fsm_ids.clear();
  check(!validLocoConfig(bad), "at least one walking state is required");
  check(config.arm_only_fsm_ids.empty() && config.arm_only_fsm_modes == std::vector<int>{0},
        "stationary arm support is disabled by default and restricted to submode zero");
  bad = config; bad.arm_only_fsm_ids = {802}; bad.arm_only_fsm_modes.clear();
  check(!validLocoConfig(bad), "an enabled arm-only state needs explicit submodes");
  bad = config; bad.arm_only_fsm_ids = {802}; bad.walking_fsm_ids.push_back(802);
  check(!validLocoConfig(bad), "walking and arm-only state allowlists must not overlap");

  // Axes to body velocity: linear without a deadband, signs of the handheld.
  auto v = decodeAxes(axes(0, 1, 0), config);
  check(near(v.vx, 0.6) && near(v.vy, 0) && near(v.omega, 0), "full forward");
  v = decodeAxes(axes(0, -0.5F, 0), config);
  check(near(v.vx, -0.2), "backward uses its own limit");
  v = decodeAxes(axes(1, 0, 0), config);
  check(near(v.vy, -0.3), "stick right moves right, which is negative vy");
  v = decodeAxes(axes(0, 0, -1), config);
  check(near(v.omega, 0.8), "stick left turns left, which is positive omega");
  LocoConfig banded = config; banded.deadband = 0.15;
  check(near(decodeAxis(0.15, 1, 1, 0.15), 0) && near(decodeAxis(0.575, 1, 1, 0.15), 0.5) &&
        near(decodeAxis(-1, 1, 0.6, 0.15), -0.6), "a deadband is undone exactly");
  check(near(decodeAxis(2.0, 1, 1, 0), 1) && near(decodeAxis(std::nan(""), 1, 1, 0), 0),
        "out-of-range and non-finite axes are bounded");

  constexpr std::int64_t t = 1000000000;
  {
    // Walking controller: the first step reports it, commands are streamed at the send rate.
    FakeApi api; LocoSink sink(config); LocoDriver driver(config);
    auto seen = driver.step(t, api, sink);
    check(seen && seen->walking && seen->state == ControllerState::Walking && seen->fsm_id == 500 &&
          seen->mode_name == "ai", "the first step reports a walking controller");
    check(api.sent.empty(), "nothing is sent before a command arrives");
    sink.write(axes(0, 1, 0));
    check(!driver.step(t + 10 * kMs, api, sink) && api.sent.size() == 1 && near(api.sent[0].vx, 0.6) &&
          near(api.sent[0].duration, 0.4), "the first command goes out at once with the watchdog duration");
    driver.step(t + 30 * kMs, api, sink);
    check(api.sent.size() == 1, "commands are not repeated faster than the send period");
    sink.write(axes(0, 0.5F, 0));
    driver.step(t + 61 * kMs, api, sink);
    check(api.sent.size() == 2 && near(api.sent[1].vx, 0.3), "the newest target is sent on the next period");
    driver.step(t + 112 * kMs, api, sink);
    check(api.sent.size() == 3, "an unchanged target is refreshed before it expires");

    // Stop: one short zero, then silence.
    sink.neutral();
    driver.step(t + 120 * kMs, api, sink);
    check(api.sent.size() == 4 && near(api.sent[3].vx, 0) && near(api.sent[3].duration, 0.2),
          "a stop sends one short zero velocity");
    driver.step(t + 200 * kMs, api, sink); driver.step(t + 400 * kMs, api, sink);
    check(api.sent.size() == 4, "after the stop nothing is sent, so the handheld is not overridden");
    sink.write(axes(0, 1, 0));
    driver.step(t + 410 * kMs, api, sink);
    check(api.sent.size() == 5, "a new command resumes sending immediately");

    // The controller is polled at its own period.
    check(api.polls == 1, "no poll inside the poll period");
    seen = driver.step(t + 510 * kMs, api, sink);
    check(seen && api.polls == 2, "polled again after the period");

    // The operator puts the controller into damping.
    api.fsm_id = 1;
    seen = driver.step(t + 1020 * kMs, api, sink);
    check(seen && !seen->walking && seen->state == ControllerState::NotWalking && seen->fsm_id == 1,
          "a non-walking state is reported");
    const auto count = api.sent.size();
    sink.write(axes(0, 1, 0));
    driver.step(t + 1100 * kMs, api, sink);
    check(api.sent.size() == count, "no velocity is sent to a controller that is not walking");
    sink.neutral();
    driver.step(t + 1110 * kMs, api, sink);
    check(api.sent.size() == count, "not even a zero is sent to a controller that is not walking");

    // The custom controller released the official mode.
    api.fsm_id = 500; api.name.clear();
    seen = driver.step(t + 1530 * kMs, api, sink);
    check(seen && !seen->walking && seen->state == ControllerState::Released, "a released controller is reported");
    api.name = "ai"; api.fsm_code = 7301;
    seen = driver.step(t + 2040 * kMs, api, sink);
    check(seen && seen->state == ControllerState::Released, "one failed poll keeps the last known state");
  }
  {
    // A released controller answers the mode query but its state machine does not.
    FakeApi api; api.name.clear(); api.fsm_code = 3102;
    LocoSink sink(config); LocoDriver driver(config);
    const auto seen = driver.step(t, api, sink);
    check(seen && seen->state == ControllerState::Released, "released is recognised without a state machine reply");
  }
  {
    // Unreachable services: reported after the failure limit, immediately at start.
    FakeApi api; api.mode_code = 3104;
    LocoSink sink(config); LocoDriver driver(config);
    auto seen = driver.step(t, api, sink);
    check(seen && !seen->walking && seen->state == ControllerState::Unreachable,
          "with no earlier knowledge a failed poll means unreachable");
    api.mode_code = 0;
    seen = driver.step(t + 510 * kMs, api, sink);
    check(seen && seen->walking, "the controller is seen once it answers");
    api.mode_code = 3104;
    seen = driver.step(t + 1020 * kMs, api, sink);
    check(seen && seen->walking && !seen->fresh, "first lost reply: still walking, but cannot qualify arms");
    seen = driver.step(t + 1530 * kMs, api, sink);
    check(seen && seen->walking, "second lost reply: still walking");
    seen = driver.step(t + 2040 * kMs, api, sink);
    check(seen && !seen->walking && seen->state == ControllerState::Unreachable,
          "the third consecutive lost reply stops the outlet");
    check(driver.pollFailures() == 4, "poll failures are counted");
  }
  {
    // Refused velocity commands force a fresh look at the controller.
    FakeApi api; LocoSink sink(config); LocoDriver driver(config);
    driver.step(t, api, sink);
    api.velocity_code = 7302;
    sink.write(axes(0, 1, 0));
    driver.step(t + 10 * kMs, api, sink); driver.step(t + 61 * kMs, api, sink);
    check(api.polls == 1, "two refusals are tolerated");
    driver.step(t + 112 * kMs, api, sink);
    const auto seen = driver.step(t + 120 * kMs, api, sink);
    check(seen && !seen->walking && seen->state == ControllerState::Unreachable && driver.sendFailures() == 3,
          "three refused commands stop the outlet even though the state machine looks fine");
  }
  {
    // Shutdown never leaves a velocity in effect.
    FakeApi api; LocoSink sink(config); LocoDriver driver(config);
    driver.step(t, api, sink);
    sink.write(axes(0, 1, 0));
    driver.step(t + 10 * kMs, api, sink);
    driver.finish(api, sink);
    check(api.sent.size() == 2 && near(api.sent[1].vx, 0), "finish sends a zero after a running command");
    FakeApi idle; LocoSink idle_sink(config); LocoDriver idle_driver(config);
    idle_driver.step(t, idle, idle_sink);
    idle_driver.finish(idle, idle_sink);
    check(idle.sent.empty(), "finish sends nothing when nothing was commanded");
  }
  {
    // Restricting modes within a walking state.
    LocoConfig strict = config; strict.walking_fsm_ids = {801}; strict.walking_fsm_modes = {0, 3};
    FakeApi api; api.fsm_id = 801; api.fsm_mode = 2;
    LocoSink sink(strict); LocoDriver driver(strict);
    auto seen = driver.step(t, api, sink);
    check(seen && seen->state == ControllerState::NotWalking, "a mode outside the configured set is not walking");
    api.fsm_mode = 3;
    seen = driver.step(t + 510 * kMs, api, sink);
    check(seen && seen->walking, "a configured mode is walking");
  }
  {
    // An unverified 802 must not acquire either walking or stationary arm capability.
    FakeApi api; api.fsm_id = 802;
    LocoSink sink(config); LocoDriver driver(config);
    const auto seen = driver.step(t, api, sink);
    check(seen && seen->state == ControllerState::NotWalking && !seen->walking,
          "802 remains unavailable without an explicit arm-only opt-in");
    sink.write(axes(0, 1, 0)); driver.step(t + 10 * kMs, api, sink);
    sink.neutral(); driver.finish(api, sink);
    check(api.sent.empty(), "unverified 802 receives neither motion nor shutdown zero velocity");
  }
  {
    LocoConfig stationary = config; stationary.arm_only_fsm_ids = {802};
    FakeApi api; api.fsm_id = 802;
    LocoSink sink(stationary); LocoDriver driver(stationary);
    auto seen = driver.step(t, api, sink);
    check(seen && seen->state == ControllerState::ArmsOnly && !seen->walking,
          "verified ai/802/0 has stationary arm capability, not walking capability");
    sink.write(axes(1, 1, 1)); driver.step(t + 10 * kMs, api, sink);
    sink.neutral(); driver.step(t + 20 * kMs, api, sink);
    sink.neutral(); driver.finish(api, sink);
    check(api.sent.empty(), "arms-only never sends velocity, including neutral and shutdown");
    api.fsm_mode = 1;
    seen = driver.step(t + 510 * kMs, api, sink);
    check(seen && seen->state == ControllerState::NotWalking && !seen->walking,
          "an unverified 802 submode has no arm capability");
    api.fsm_mode = 0; api.name = "normal";
    seen = driver.step(t + 1020 * kMs, api, sink);
    check(seen && seen->state == ControllerState::NotWalking,
          "arm-only requires the ai controller mode name");
    api.name = "ai"; api.fsm_id = 803;
    seen = driver.step(t + 1530 * kMs, api, sink);
    check(seen && seen->state == ControllerState::NotWalking,
          "an unverified neighbouring state cannot use stationary arm support");
    api.fsm_id = 802;
    seen = driver.step(t + 2040 * kMs, api, sink);
    check(seen && seen->state == ControllerState::ArmsOnly, "a verified arm-only state returns");
    api.mode_code = 3104;
    seen = driver.step(t + 2550 * kMs, api, sink);
    check(seen && seen->state == ControllerState::Unreachable && !seen->walking,
          "the first lost mode RPC immediately revokes stationary arm capability");
    driver.step(t + 3060 * kMs, api, sink);
    seen = driver.step(t + 3570 * kMs, api, sink);
    check(seen && seen->state == ControllerState::Unreachable && !seen->walking,
          "stationary arm capability stays revoked during further RPC failures");
    check(api.sent.empty(), "a lost arm-only controller never triggers a velocity command");
    api.mode_code = 0;
    seen = driver.step(t + 4080 * kMs, api, sink);
    check(seen && seen->state == ControllerState::ArmsOnly && !seen->walking,
          "only a successful current mode and FSM poll restores stationary capability");
    api.fsm_code = 7301;
    seen = driver.step(t + 4590 * kMs, api, sink);
    check(seen && seen->state == ControllerState::Unreachable && !seen->walking,
          "the first lost FSM RPC also immediately revokes stationary arm capability");
    api.fsm_code = 0;
    seen = driver.step(t + 5100 * kMs, api, sink);
    driver.step(t + 5110 * kMs, api, sink); sink.neutral(); driver.finish(api, sink);
    check(seen && seen->state == ControllerState::ArmsOnly && !seen->walking && api.sent.empty(),
          "recovered stationary capability never replays a queued body command or shutdown zero");
  }
  {
    // Resume can clear an explicit arm pause, but never opens body velocity.
    LocoConfig stationary = config; stationary.arm_only_fsm_ids = {802};
    FakeApi api; api.fsm_id = 802;
    LocoSink sink(stationary); LocoDriver driver(stationary);
    OutletCore outlet(300, true, sink, 0.2, SinkKind::Loco, true);
    const auto seen = driver.step(t, api, sink);
    outlet.observe(seen->walking, seen->fsm_id, seen->fsm_mode, seen->state);
    IpcCommand operation; operation.kind = IpcKind::Pause;
    IpcStatus reply;
    outlet.packet(operation, t, reply);
    operation.kind = IpcKind::Resume;
    outlet.packet(operation, t + kMs, reply);
    check((reply.flags & OperationAccepted) && (reply.flags & Holding) && !(reply.flags & Ready) &&
          !(reply.flags & Paused), "an explicit arms-only resume clears pause while velocity stays held");
    IpcCommand movement; movement.sequence = 1; movement.ly = 1;
    outlet.packet(movement, t + 2 * kMs, reply); outlet.flush(t + 2 * kMs);
    driver.step(t + 10 * kMs, api, sink); driver.finish(api, sink);
    check(api.sent.empty(), "paused and resumed stationary arm mode still sends zero velocity RPCs");
  }
  {
    FakeApi api;
    LocoSink sink(config);
    LocoDriver driver(config);
    OutletCore outlet(300, true, sink, 0.2, SinkKind::Loco, true);
    const auto seen = driver.step(t, api, sink);
    outlet.observe(seen->walking, seen->fsm_id, seen->fsm_mode, seen->state);
    IpcCommand movement;
    IpcStatus reply;
    movement.sequence = 1;
    movement.ly = 1;
    outlet.packet(movement, t, reply);
    outlet.inhibitArmVelocity(true);
    outlet.flush(t);
    driver.step(t, api, sink);
    check(api.sent.empty(), "arm reservation discards velocity already waiting for the SDK mailbox");
    IpcCommand resume;
    resume.kind = IpcKind::Resume;
    outlet.packet(resume, t, reply);
    check((reply.flags & ArmVelocityInhibited) && !(reply.flags & (Ready | OperationAccepted)),
          "ordinary resume cannot reopen velocity during an arm reservation");
  }
  testArmMode();
  std::cout << "loco_sink checks=" << checks << "\n";
}
