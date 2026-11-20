#include "navigation_bridge/arm_mode_coordinator.hpp"
#include "navigation_bridge/arm_step.hpp"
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
  const bool walking = fsm_id == 501 || (fsm_id == 802 && fsm_mode == 0);
  return {walking, fsm_id, fsm_mode, walking ? ControllerState::Walking : ControllerState::ArmsOnly, "ai", fresh};
}

void testWalkRunVelocity()
{
  constexpr std::int64_t now = 1000 * kMs;
  LocoConfig config;
  config.walking_fsm_ids.push_back(802);
  FakeApi api;
  api.fsm_id = 802;
  LocoSink sink(config);
  LocoDriver driver(config);
  OutletCore outlet(300, true, sink, 0.2, SinkKind::Loco, true);
  auto poll = [&](std::int64_t stamp) {
    const auto seen = driver.step(stamp, api, sink);
    check(seen.has_value(), "expected a fresh FSM poll");
    outlet.observe(seen->walking, seen->fsm_id, seen->fsm_mode, seen->state);
  };
  IpcStatus reply;
  IpcCommand movement;
  movement.sequence = 1;
  movement.ly = 0.5F;
  poll(now);
  reply = outlet.status(now);
  check((reply.flags & Ready) && reply.fsm_id == 802 && reply.fsm_mode == 0 &&
        reply.controller_state == static_cast<std::uint8_t>(ControllerState::Walking),
        "explicitly enabled ai/802/0 reports the shared velocity outlet ready");
  outlet.packet(movement, now, reply);
  outlet.flush(now);
  driver.step(now + kMs, api, sink);
  check(api.sent.size() == 1 && near(api.sent.front().vx, 0.3),
        "a fresh movement command reaches SetVelocity in official walk-run");

  movement.sequence++;
  outlet.packet(movement, now + 2 * kMs, reply);
  outlet.inhibitArmVelocity(true);
  outlet.flush(now + 2 * kMs);
  driver.step(now + 2 * kMs, api, sink);
  check(api.sent.size() == 2 && near(api.sent.back().vx, 0),
        "arm reservation replaces queued and active walk-run velocity with neutral");
  IpcCommand resume;
  resume.kind = IpcKind::Resume;
  outlet.packet(resume, now + 3 * kMs, reply);
  check((reply.flags & ArmVelocityInhibited) && !(reply.flags & (Ready | OperationAccepted)),
        "operator resume cannot bypass the arm velocity reservation in walk-run");
  outlet.inhibitArmVelocity(false);
  driver.step(now + 4 * kMs, api, sink);
  check(api.sent.size() == 2, "a completed reservation leaves the old velocity discarded");

  api.fsm_mode = 1;
  poll(now + 510 * kMs);
  check(!(outlet.status(now + 510 * kMs).flags & Ready),
        "explicit walk-run enable grants no velocity in ai/802/1");
  api.fsm_mode = 0;
  api.name = "normal";
  poll(now + 1020 * kMs);
  outlet.packet(resume, now + 1021 * kMs, reply);
  check(!(reply.flags & (Ready | OperationAccepted)) &&
        reply.controller_state == static_cast<std::uint8_t>(ControllerState::NotWalking),
        "802/0 without the ai mode name is not a qualified velocity outlet");
  movement.sequence++;
  outlet.packet(movement, now + 1022 * kMs, reply);
  outlet.flush(now + 1022 * kMs);
  driver.step(now + 1030 * kMs, api, sink);
  check(api.sent.size() == 2, "unsupported walk-run state issues no further velocity");

  api.name = "ai";
  poll(now + 1530 * kMs);
  outlet.packet(resume, now + 1531 * kMs, reply);
  check((reply.flags & Ready) && api.sent.size() == 2,
        "resuming a fresh ai/802/0 does not replay old motion");
  movement.sequence++;
  outlet.packet(movement, now + 1532 * kMs, reply);
  outlet.flush(now + 1532 * kMs);
  driver.step(now + 1533 * kMs, api, sink);
  check(api.sent.size() == 3 && near(api.sent.back().vx, .3),
        "fresh velocity can be sent after resuming");

  api.fsm_code = 7301;
  poll(now + 2040 * kMs);
  reply = outlet.status(now + 2040 * kMs);
  check(!(reply.flags & Ready) &&
        reply.controller_state == static_cast<std::uint8_t>(ControllerState::Unreachable) &&
        api.sent.size() == 3, "the first failed 802 readback revokes active velocity");
  api.fsm_code = 0;
  poll(now + 2550 * kMs);
  movement.sequence++;
  outlet.packet(movement, now + 2551 * kMs, reply);
  outlet.flush(now + 2551 * kMs);
  driver.step(now + 2552 * kMs, api, sink);
  const bool replayed = std::any_of(api.sent.begin() + 3, api.sent.end(), [](const Sent &command) {
    return command.vx != 0 || command.vy != 0 || command.omega != 0;
  });
  check(!(outlet.status(now + 2552 * kMs).flags & Ready) && !replayed,
        "post-loss readback recovery alone does not return to autonomous motion");
}

void testArmStep()
{
  std::int64_t now = 2000 * kMs;
  IpcCommand p;
  p.kind = IpcKind::ArmStep; p.sequence = now; p.reserved3 = 17;
  p.lx = 0.06F; p.ly = -0.08F; p.rx = 10;
  check(validIpcCommand(p), "combined bounded translation and turn are valid");
  p.lx = 0.08F;
  check(!validIpcCommand(p), "combined translation length is bounded");
  p.lx = 0; p.ly = 0; p.rx = 11;
  check(!validIpcCommand(p), "rotation is bounded");
  p.rx = 0;
  check(!validIpcCommand(p), "empty adjustment is refused");
  p.lx = 0.06F; p.ly = -0.08F; p.rx = 10;
  IpcCommand query = p;
  query.kind = IpcKind::ArmStepStatus; query.lx = query.ly = query.rx = 0;
  IpcCommand cancel = query; cancel.kind = IpcKind::ArmStepCancel;
  check(validIpcCommand(query) && validIpcCommand(cancel), "query and cancel use an owner and operation id");
  ArmStep step;
  check(!step.request(p, now, false) && !step.next(now), "an unqualified reservation cannot step");
  check(step.request(p, now, true) == ArmStepActive, "accepted");
  const auto original_start = p;
  p.ly = 0;
  check(!step.request(p, now, true), "same id with a different plan is refused");
  p = original_start;
  auto first = step.next(now);
  check(first && !first->stop && near(first->duration_s, 0.5) &&
        near(first->velocity.vx, 0.12) && near(first->velocity.vy, -0.16) &&
        near(first->velocity.omega, 20 * 0.01745329252),
        "combined adjustment is one continuous finite command at the increased speed");
  check(near(first->velocity.vx * first->duration_s, 0.06) &&
        near(first->velocity.vy * first->duration_s, -0.08) &&
        near(first->velocity.omega * first->duration_s, 10 * 0.01745329252),
        "one command encodes the requested open-loop displacement on every axis");
  step.complete(*first, 0, now + 20 * kMs);
  for (int elapsed = 100; elapsed <= 400; elapsed += 100) {
    check(step.request(query, now + elapsed * kMs, true) == ArmStepActive,
          "owner queries maintain the movement heartbeat");
    step.watch(now + elapsed * kMs, true);
    check(!step.next(now + elapsed * kMs), "no short pulse or zero interrupts the continuous movement");
  }
  check(step.request(p, now + 490 * kMs, true) == ArmStepActive &&
        step.request(query, now + 490 * kMs, true) == ArmStepActive,
        "duplicate starts and late queries are accepted without restarting the plan");
  auto zero = step.next(now + 501 * kMs);
  check(zero && zero->stop && near(zero->duration_s, 0.2) &&
        near(zero->velocity.vx, 0) && near(zero->velocity.vy, 0) && near(zero->velocity.omega, 0),
        "zero is due at the dispatch deadline, not a new duration after RPC completion or a retry");
  step.complete(*zero, 0, now + 521 * kMs);
  now += 600 * kMs;
  check(step.request(query, now, false) == ArmStepFinished && step.request(p, now, true) == ArmStepFinished &&
        !step.next(now), "terminal receipts do not replay");
  cancel.sequence = now; p.sequence = now; query.sequence = now;
  check(step.request(cancel,now,true)==ArmStepInterrupted && step.request(p,now,true)==ArmStepInterrupted &&
        !step.next(now), "early cancellation fences delayed dispatch");
  now += kMs; p.sequence = now; query.sequence = now;
  check(step.request(p,now,true)==ArmStepActive, "next adjustment is accepted");
  first = step.next(now);
  check(first && !first->stop,"movement command is issued");
  IpcCommand foreign = query; foreign.reserved3 += 1;
  check(!step.request(foreign,now+499*kMs,false), "foreign session cannot renew the heartbeat");
  step.watch(now+500*kMs, true); // Loss during an in-flight SDK call.
  step.complete(*first,0,now+510*kMs);
  zero = step.next(now+510*kMs);
  check(zero && zero->stop,"expired heartbeat schedules only a zero");
  step.complete(*zero,0,now+520*kMs);
  check(step.request(query,now+520*kMs,true)==ArmStepInterrupted, "watchdog interrupts permanently");
  now+=1000*kMs; p.sequence=now; query.sequence=now;
  check(step.request(p,now,true)==ArmStepActive, "new id after interruption");
  first=step.next(now); step.complete(*first,1,now);
  const auto refused_zero=step.next(now);
  check(refused_zero && refused_zero->stop,"SDK refusal leads to zero");
  step.complete(*refused_zero,1,now);
  check(step.request(query,now,true)==(ArmStepInterrupted | ArmStepStopUnconfirmed),
        "failed final zero preserves an unconfirmed stop on historical queries");
  cancel.sequence=now;
  check(step.request(cancel,now,false)==(ArmStepInterrupted | ArmStepStopUnconfirmed),
        "repeat cancel cannot confirm a previously refused zero");
  check(!step.request(original_start,now,true) && !step.next(now), "older ids cannot be replayed");
  now+=kMs; p.sequence=now;
  check(!step.request(p,now+2000*kMs,true), "a delayed new start cannot initiate motion");
  check(step.request(p,now,true)==ArmStepActive, "fresh request may begin");
  step.watch(now,false);
  check(!step.next(now) && step.request(p,now,false)==ArmStepInterrupted,
        "loss of control before dispatch sends no motion");

  for (const bool cancel_requested : {false, true}) {
    now += 1000 * kMs; p.sequence = query.sequence = cancel.sequence = now;
    check(step.request(p, now, true) == ArmStepActive, "new plan starts for interruption test");
    first = step.next(now); step.complete(*first, 0, now + 10 * kMs);
    if (cancel_requested)
      check(step.request(cancel, now + 100 * kMs, true) == ArmStepActive,
            "cancellation awaits a confirmed zero");
    else
      step.watch(now + 100 * kMs, false);
    zero = step.next(now + 100 * kMs);
    check(zero && zero->stop, "cancellation and permission loss stop before the planned deadline");
    step.complete(*zero, 0, now + 110 * kMs);
    check(step.request(query, now + 110 * kMs, true) == ArmStepInterrupted &&
          !step.next(now + 120 * kMs), "interrupted movement cannot resume after the zero");
  }

  struct Target {float forward, left, turn;};
  for (const auto target : {Target{0.1F, 0, 0}, Target{-0.1F, 0, 0},
                            Target{0, 0.1F, 0}, Target{0, -0.1F, 0},
                            Target{0, 0, 10}, Target{0, 0, -10}}) {
    ArmStep axis_step;
    now += 2000 * kMs;
    p.sequence = query.sequence = now;
    p.lx = target.forward; p.ly = target.left; p.rx = target.turn;
    check(axis_step.request(p, now, true) == ArmStepActive, "axis adjustment is admitted");
    const auto dispatch = now + 200 * kMs;
    first = axis_step.next(dispatch);
    check(first && !first->stop && near(first->duration_s, 0.5) &&
          first->duration_s <= ArmStep::kMaxCommandSeconds + 1e-6,
          "waiting before dispatch does not consume the finite movement duration");
    check(near(first->velocity.vx, target.forward ? std::copysign(0.2, target.forward) : 0) &&
          near(first->velocity.vy, target.left ? std::copysign(0.2, target.left) : 0) &&
          near(first->velocity.omega, target.turn ? std::copysign(20 * 0.01745329252, target.turn) : 0),
          "forward, reverse, lateral and turn commands use the requested signs and increased limits");
    axis_step.complete(*first, 0, dispatch + 20 * kMs);
    axis_step.request(query, dispatch + 250 * kMs, true);
    axis_step.watch(dispatch + 250 * kMs, true);
    check(!axis_step.next(dispatch + 250 * kMs), "axis movement is not broken into short pulses");
    zero = axis_step.next(dispatch + 501 * kMs);
    check(zero && zero->stop, "axis movement ends at its dispatch-relative deadline");
    axis_step.complete(*zero, 0, dispatch + 510 * kMs);
    check(axis_step.request(query, dispatch + 510 * kMs, true) == ArmStepFinished,
          "axis movement reports finished only after its final zero succeeds");
  }

  ArmStep delayed_rpc;
  now += 2000 * kMs; p.sequence = query.sequence = now;
  p.lx = 0.1F; p.ly = p.rx = 0;
  check(delayed_rpc.request(p, now, true) == ArmStepActive, "delayed RPC scenario starts");
  first = delayed_rpc.next(now);
  for (int elapsed : {200, 400, 600})
    check(delayed_rpc.request(query, now + elapsed * kMs, true) == ArmStepActive,
          "independent status requests keep ownership alive during an SDK call");
  delayed_rpc.watch(now + 700 * kMs, true);
  delayed_rpc.complete(*first, 0, now + 700 * kMs);
  zero = delayed_rpc.next(now + 700 * kMs);
  check(zero && zero->stop, "an SDK reply after the movement deadline is followed immediately by zero");
  delayed_rpc.complete(*zero, 0, now + 710 * kMs);
  check(delayed_rpc.request(query, now + 710 * kMs, true) == ArmStepFinished &&
        !delayed_rpc.next(now + 800 * kMs), "late acknowledgement never starts another movement duration");

  ArmStep failed_stop;
  now += 2000 * kMs; p.sequence = query.sequence = now;
  check(failed_stop.request(p, now, true) == ArmStepActive, "final-zero failure scenario starts");
  first = failed_stop.next(now); failed_stop.complete(*first, 0, now + 10 * kMs);
  failed_stop.request(query, now + 400 * kMs, true);
  zero = failed_stop.next(now + 501 * kMs);
  check(zero && zero->stop, "successful movement still needs a final zero");
  failed_stop.complete(*zero, 1, now + 510 * kMs);
  check(failed_stop.request(query, now + 510 * kMs, true) ==
        (ArmStepInterrupted | ArmStepStopUnconfirmed),
        "a refused final zero cannot turn a normal timed movement into a finished receipt");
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
    mode.bodySample(true, now, true);
    mode.pelvisSample(true, now);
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
  check(!mode.permitsStep(owner,now,true), "reservation alone is insufficient to move the base");
  IpcCommand report; report.kind=IpcKind::Status; report.sequence=now;
  report.reserved2=static_cast<std::uint16_t>(ArmActivity::Controlling);
  mode.armActivity(report,now);
  check(mode.permitsStep(owner,now,true) && !mode.permitsStep(owner+1,now,true) &&
        !mode.permitsStep(owner,now,false), "only the arm owner with healthy priority can step");
  check(!step(501, 1) && mode.ready() && mode.inhibited(),
        "501/1 keeps an existing arm lease and keeps walking inhibited");
  check(mode.permitsStep(owner,now,true), "an existing arm task may adjust the base in 501/1");
  mode.bodySample(false,now,false);
  check(mode.permitsStep(owner,now,true), "valid moving body feedback permits an ongoing adjustment");
  mode.bodySample(std::nullopt,now,false);
  check(!mode.permitsStep(owner,now,true), "non-finite body feedback cannot refresh the step permit");
  mode.bodySample(true,now,true);
  check(!mode.permitsStep(owner,now+101*kMs,true), "expired outlet heartbeats cannot authorize movement");
  report.sequence=now; report.reserved2=static_cast<std::uint16_t>(ArmActivity::Inactive);
  mode.armActivity(report,now);
  check(!mode.permitsStep(owner,now,true), "arm release stops a step");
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
  check(!mode.resume(now, true, true), "one regular readback after failure cannot authorize recovery");
  mode.observe(observed(501), ++now);
  check(mode.resume(now, true, true), "resume in the verified regular state after external handback");
  check(mode.command(IpcKind::ArmReserve, owner, now, true, true) &&
        mode.command(IpcKind::ArmEnter, owner, now, true, true), "reserve again after recovery");
  for (int i = 0; i < 34; ++i) step(501);
  check(mode.ready(), "a new regular reservation reaches ready");
  for (int i = 0; i < 100; ++i) step(501);
  check(!mode.ready() && mode.inhibited(), "an unused reservation expires without reopening velocity");
  mode.observe(observed(501), ++now);
  mode.observe(observed(501), ++now);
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
  mode.observe(observed(501), ++now);
  mode.observe(observed(501), ++now);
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

  mode.observe(observed(501),++now);
  mode.observe(observed(501),++now);
  mode.bodySample(true,now,true);
  mode.pelvisSample(true,now);
  check(mode.resume(now,true,true),"operator recovery before testing a new adjustment");
  engage_regular();
  check(mode.command(IpcKind::ArmFinish,owner,now,true,true),"handback may start while a step is interrupted");
  auto restore = [&](bool step_active) {
    now += 100*kMs;
    mode.observe(observed(501),now); mode.bodySample(true,now,true);
    mode.pelvisSample(true,now);
    return mode.advance(now,true,true,step_active);
  };
  for (int i=0;i<15;++i)
    check(!restore(true) && mode.inhibited(),"in-flight SDK step blocks restoration even if body seems still");
  mode.stepRpcComplete(now,true,true);
  for (int i=0;i<9;++i)
    check(!restore(false) && mode.inhibited(),"standing dwell follows confirmed final zero");
  check(!restore(false) && !mode.inhibited(),"handback completes after zero and fresh standing dwell");
  engage_regular();
  mode.stepRpcComplete(now,true,false);
  check(!mode.ready() && mode.inhibited(),"failed zero revokes arm grant and locks ordinary walking");
  for (int i=0;i<16;++i) {
    restore(false);
    check(!mode.resume(now,true,true),"operator recovery waits out possible RPC effects and a standing dwell");
  }
  restore(false);
  check(!mode.resume(now,true,true,true),"resume never races an in-flight pulse");
  check(mode.resume(now,true,true),"fresh stable body and completed step allow operator recovery");
}

void testRegularArmBalanceCorrection()
{
  const std::int64_t start = 1000 * kMs;
  constexpr std::uint64_t owner = 9;
  ArmModeCoordinator mode(true, 700 * kMs);
  mode.observe(observed(501), start);
  check(mode.command(IpcKind::ArmReserve, owner, start, true, true) &&
        mode.command(IpcKind::ArmEnter, owner, start, true, true), "reserve regular arm in place");
  auto advance = [&](std::int64_t offset_ms, bool imu_stable) {
    const auto now = start + offset_ms * kMs;
    mode.bodySample(false, now, imu_stable);  // A leg motor keeps correcting.
    mode.observe(observed(501), now);
    check(mode.advance(now, true, true) == 0, "same-mode handoff never writes the FSM");
  };
  mode.pelvisSample(true, start + 650 * kMs);
  advance(650, true);
  advance(680, true);
  check(!mode.ready(), "even a stationary pelvis must wait out past navigation velocity");
  advance(751, true);
  check(!mode.ready(), "stale pelvis odometry cannot confirm the base is still");
  mode.pelvisSample(false, start + 760 * kMs);
  advance(760, true);
  check(!mode.ready(), "a moving pelvis blocks stationary arm entry");
  mode.pelvisSample(true, start + 770 * kMs);
  advance(770, false);
  check(!mode.ready(), "an unstable IMU blocks entry even with stationary odometry");
  const auto now = start + 780 * kMs;
  mode.bodySample(std::nullopt, now, true);
  mode.observe(observed(501), now);
  check(!mode.advance(now, true, true) && !mode.ready(), "invalid LowState cannot confirm entry");
  advance(790, true);
  check(mode.ready(), "fresh stationary pelvis and stable IMU permit an ankle correction");

  // Loss of the arm outlet without a body step is the field recovery case.
  mode.requireRecovery();
  const auto t = start + 900 * kMs;
  mode.observe(observed(501), t);
  mode.observe(observed(501), t + 1);
  mode.bodySample(false, t + 1, true);
  check(!mode.resume(t + 1, true, true), "recovery also requires a fresh stationary pelvis");
  mode.pelvisSample(true, t + 1);
  check(!mode.resume(t + 1, false, true) && !mode.resume(t + 1, true, false) &&
        !mode.resume(t + 1, true, true, true), "manual input, active arm or step still block recovery");
  check(mode.resume(t + 1, true, true), "confirmed handback can recover during balance corrections");

  check(mode.command(IpcKind::ArmReserve, owner, t + 1, true, true) &&
        mode.command(IpcKind::ArmEnter, owner, t + 1, true, true), "reserve again in regular mode");
  mode.pelvisSample(true, start + 1610 * kMs);
  advance(1610, true);
  advance(1620, true);
  check(mode.ready(), "second regular reservation reaches ready");
  check(mode.command(IpcKind::ArmFinish, owner, start + 1620 * kMs, true, true), "regular handback starts");
  advance(1630, true);
  check(mode.inhibited(), "regular handback still needs two fresh mode observations");
  advance(1640, true);
  check(!mode.inhibited(), "stationary base permits regular handback despite ankle corrections");

  ArmModeCoordinator restarted(true, 700 * kMs);
  restarted.requireRecovery();
  restarted.observe(observed(501), t);
  restarted.observe(observed(501), t + 1);
  restarted.pelvisSample(true, t + 1);
  restarted.bodySample(false, t + 1, true);
  check(!restarted.resume(t + 1, true, true), "a fresh outlet cannot assume an unknown lease was arm-only");

  for (const auto source : {501, 802}) {
    ArmModeCoordinator blocked(true, 700 * kMs);
    blocked.observe(observed(source), start);
    check(blocked.command(IpcKind::ArmReserve, owner, start, true, true) &&
          blocked.command(IpcKind::ArmEnter, owner, start, true, true), "reserve for timeout");
    for (int elapsed = 50; elapsed <= 6100; elapsed += 50) {
      const auto sample = start + elapsed * kMs;
      blocked.observe(observed(source), sample);
      // A stable pelvis cannot substitute for stopped legs during a mode switch;
      // stationary legs cannot substitute for missing pelvis data in regular mode.
      blocked.bodySample(source == 501, sample, true);
      if (source == 802) blocked.pelvisSample(true, sample);
      check(!blocked.advance(sample, true, true) && !blocked.ready(), "invalid evidence cannot open a lease");
    }
    check(blocked.state() == ((4U << 8U) | 5U), "entry with missing standing evidence times out");
  }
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
  testWalkRunVelocity();
  testArmMode();
  testRegularArmBalanceCorrection();
  testArmStep();
  std::cout << "loco_sink checks=" << checks << "\n";
}
