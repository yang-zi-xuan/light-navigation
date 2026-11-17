#include "navigation_bridge/outlet_core.hpp"
#include <cstdlib>
#include <iostream>
#include <string>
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
struct FakeSink final : OutletSink
{
  std::vector<OutletAxes> written;
  int neutrals{0};
  bool accept_write{true}, accept_neutral{true};
  bool write(const OutletAxes &axes) override {written.push_back(axes); return accept_write;}
  bool neutral() override {++neutrals; return accept_neutral;}
};
IpcCommand command(std::uint64_t sequence, float ly = .5F)
{
  IpcCommand value; value.sequence = sequence; value.ly = ly; return value;
}
IpcCommand operation(IpcKind kind, std::uint64_t sequence)
{
  IpcCommand value; value.kind = kind; value.sequence = sequence; return value;
}
constexpr std::int64_t kMs = 1000000;
}

int main()
{
  constexpr std::int64_t t = 1000000000;
  FakeSink sink;
  OutletCore core(100, true, sink, 0.2);
  IpcStatus reply;

  core.tick(t);
  check(sink.neutrals == 0 && sink.written.empty(), "a fresh outlet is already neutral and sends nothing");

  // The newest admitted command of one drain is forwarded once.
  check(!core.packet(command(10, .3F), t, reply), "velocity commands are never answered");
  check(!core.packet(command(11, .6F), t, reply) && !core.packet(command(9, .9F), t, reply), "commands queue silently");
  check(core.flush(t) && sink.written.size() == 1 && sink.written[0].ly == .6F,
        "only the newest command in sequence order is written");
  check(core.flush(t) && sink.written.size() == 1, "a drain without a command writes nothing");
  check(!core.packet(command(11, .9F), t + kMs, reply) && core.flush(t + kMs) && sink.written.size() == 1,
        "a repeated sequence is dropped");

  // Commands stop arriving: one neutral output, not a stream.
  core.tick(t + 150 * kMs);
  check(sink.neutrals == 0, "the last command stays in effect inside the timeout");
  core.tick(t + 250 * kMs); core.tick(t + 400 * kMs);
  check(sink.neutrals == 1, "the watchdog sends a single neutral output");
  core.packet(command(20), t + 500 * kMs, reply);
  check(core.flush(t + 500 * kMs) && sink.written.size() == 2, "output resumes with the next command");

  // Buttons are never forwarded.
  auto keyed = command(21); keyed.keys = 1;
  core.packet(keyed, t + 510 * kMs, reply);
  check(core.flush(t + 510 * kMs) && sink.written.size() == 2, "a packet carrying keys is refused");

  // Status queries and operations are answered with the request sequence.
  check(core.packet(operation(IpcKind::Status, 77), t + 520 * kMs, reply) && reply.reply_sequence == 77 &&
        (reply.flags & Ready) && !(reply.flags & OperationAccepted), "status query: answered, nothing accepted");
  check(reply.sink == static_cast<std::uint8_t>(SinkKind::Stick) &&
        reply.controller_state == static_cast<std::uint8_t>(ControllerState::Unobserved),
        "the joystick output reports that it cannot see its controller");

  // Handheld input wins at once and releases at neutral.
  core.remote({0, .4F, 0, 0, 0}, RemoteSource::WirelessController, t + 600 * kMs);
  check(sink.neutrals == 2, "handheld input forces a neutral output");
  core.packet(command(30), t + 610 * kMs, reply);
  check(core.flush(t + 610 * kMs) && sink.written.size() == 2, "commands are dropped during a takeover");
  check(core.packet(operation(IpcKind::Status, 78), t + 610 * kMs, reply) &&
        (reply.flags & ManualLatched) && !(reply.flags & Ready) && reply.reason == GateReason::Manual,
        "takeover is reported");
  check(core.packet(operation(IpcKind::Resume, 79), t + 620 * kMs, reply) && !(reply.flags & OperationAccepted),
        "resume cannot override an active handheld");
  core.remote({}, RemoteSource::WirelessController, t + 700 * kMs);
  core.packet(command(31), t + 710 * kMs, reply);
  check(core.flush(t + 710 * kMs) && sink.written.size() == 3, "a neutral handheld releases the outlet");

  // A handheld sample arriving between admission and the write still wins.
  core.packet(command(32), t + 720 * kMs, reply);
  core.remote({.5F, 0, 0, 0, 0}, RemoteSource::LowState, t + 721 * kMs);
  check(core.flush(t + 722 * kMs) && sink.written.size() == 3, "priority is checked again at the write");
  core.remote({}, RemoteSource::LowState, t + 800 * kMs);

  // Explicit pause holds neutral until resume; enable also lifts it.
  core.packet(command(40), t + 900 * kMs, reply);
  check(core.packet(operation(IpcKind::Pause, 80), t + 900 * kMs, reply) && (reply.flags & OperationAccepted) &&
        (reply.flags & Paused), "pause accepted");
  check(core.flush(t + 900 * kMs) && sink.written.size() == 3, "pause drops the command pending in the same drain");
  core.packet(command(41), t + 910 * kMs, reply);
  check(core.flush(t + 910 * kMs) && sink.written.size() == 3, "commands are dropped while paused");
  check(core.packet(operation(IpcKind::Resume, 81), t + 920 * kMs, reply) && (reply.flags & OperationAccepted) &&
        (reply.flags & Ready), "resume accepted");
  core.packet(command(42), t + 930 * kMs, reply);
  check(core.flush(t + 930 * kMs) && sink.written.size() == 4, "output continues after resume");
  const int before_clear = sink.neutrals;
  core.packet(command(43), t + 940 * kMs, reply);
  check(core.packet(operation(IpcKind::Clear, 82), t + 940 * kMs, reply) && (reply.flags & OperationAccepted),
        "clear accepted");
  check(core.flush(t + 940 * kMs) && sink.written.size() == 4 && sink.neutrals == before_clear + 1,
        "clear drops the pending command and goes neutral");

  // Controller observations: hold until walking, hold again when it stops.
  FakeSink loco_sink;
  OutletCore loco(200, true, loco_sink, 0.2, SinkKind::Loco, true);
  check(loco.output().sink == static_cast<std::uint8_t>(SinkKind::Loco) && loco.output().walking == 0,
        "an observed controller starts held");
  loco.packet(command(1), t, reply);
  check(loco.packet(operation(IpcKind::Status, 90), t, reply) && !(reply.flags & Ready) &&
        (reply.flags & Holding) && reply.reason == GateReason::Holding && reply.sink == 2 &&
        reply.controller_state == static_cast<std::uint8_t>(ControllerState::Unknown),
        "output is held and the sink is reported before the controller is seen walking");
  loco.observe(true, 500, 0, ControllerState::Walking);
  check(loco.output().walking == 1 && loco.output().fsm_id == 500 &&
        loco.packet(operation(IpcKind::Status, 91), t + kMs, reply) && (reply.flags & Ready) &&
        !(reply.flags & Holding) && reply.fsm_id == 500 &&
        reply.controller_state == static_cast<std::uint8_t>(ControllerState::Walking),
        "a controller already walking when first seen needs no resume");
  loco.packet(command(2), t + 2 * kMs, reply);
  check(loco.flush(t + 2 * kMs) && loco_sink.written.size() == 1, "output flows while walking");
  loco.observe(false, 1, 0, ControllerState::NotWalking);
  check(loco.output().walking == 0 && loco_sink.neutrals == 1, "the controller leaving walking state goes neutral");
  loco.packet(command(3), t + 3 * kMs, reply);
  check(loco.flush(t + 3 * kMs) && loco_sink.written.size() == 1, "a stopped controller takes no commands");
  check(loco.packet(operation(IpcKind::Resume, 92), t + 4 * kMs, reply) && !(reply.flags & OperationAccepted),
        "resume is refused while the controller is not walking");
  loco.observe(true, 500, 0, ControllerState::Walking);
  check(loco.packet(operation(IpcKind::Status, 93), t + 5 * kMs, reply) && (reply.flags & Holding),
        "a returning controller stays held until the operator resumes");
  check(loco.packet(operation(IpcKind::Resume, 94), t + 6 * kMs, reply) && (reply.flags & OperationAccepted) &&
        (reply.flags & Ready), "the operator resumes a walking controller");
  loco.packet(command(4), t + 7 * kMs, reply);
  check(loco.flush(t + 7 * kMs) && loco_sink.written.size() == 2, "output continues after the resume");

  // An explicitly verified stationary arm state must never admit body commands.
  FakeSink arm_sink;
  OutletCore arms(201, true, arm_sink, 0.2, SinkKind::Loco, true);
  arms.observe(false, 802, 0, ControllerState::ArmsOnly);
  check(arms.packet(operation(IpcKind::Status, 100), t, reply) && (reply.flags & Holding) &&
        !(reply.flags & Ready) && reply.controller_state == static_cast<std::uint8_t>(ControllerState::ArmsOnly) &&
        arms.output().walking == 0 && validIpcStatus(reply), "arms-only is a valid 64-byte status with velocity held");
  check(std::string(controllerStateName(reply.controller_state)) == "arms_only", "arms-only has its own state name");
  IpcStatus invalid = reply; invalid.controller_state = 7;
  check(!validIpcStatus(invalid), "unknown controller states are refused");
  invalid = reply; invalid.sink = 3;
  check(!validIpcStatus(invalid), "unknown sink states are refused");
  arms.packet(command(1), t + kMs, reply); arms.flush(t + kMs);
  check(arm_sink.written.empty(), "no body command is forwarded in arms-only state");
  arms.packet(operation(IpcKind::Pause, 101), t + 2 * kMs, reply);
  check((reply.flags & Paused) && (reply.flags & Holding), "arms-only keeps an explicit pause visible");
  arms.packet(operation(IpcKind::Resume, 102), t + 3 * kMs, reply);
  check((reply.flags & OperationAccepted) && !(reply.flags & Paused) && (reply.flags & Holding) &&
        !(reply.flags & Ready), "operator resume clears arm pause without enabling walking");
  arms.packet(command(2), t + 4 * kMs, reply); arms.flush(t + 4 * kMs);
  check(arm_sink.written.empty(), "resume cannot make arms-only body velocity available");
  arms.remote({0, .5F, 0, 0, 0}, RemoteSource::WirelessController, t + 5 * kMs);
  arms.packet(operation(IpcKind::Resume, 103), t + 6 * kMs, reply);
  check(!(reply.flags & OperationAccepted) && (reply.flags & ManualLatched) && (reply.flags & RemoteActive) &&
        (reply.flags & Holding) && !(reply.flags & Ready), "arms-only resume never overrides an active handheld");
  arms.remote({}, RemoteSource::WirelessController, t + 7 * kMs);
  arms.packet(operation(IpcKind::Resume, 104), t + 8 * kMs, reply);
  check((reply.flags & OperationAccepted) && (reply.flags & Holding) && !(reply.flags & Ready),
        "after handheld neutral an explicit arm resume still leaves body velocity disabled");
  for(const auto state:{ControllerState::Unknown,ControllerState::NotWalking}) {
    arms.observe(false, 802, 0, state);
    arms.packet(operation(IpcKind::Resume, 105), t + 9 * kMs, reply);
    check(!(reply.flags & OperationAccepted) && (reply.flags & Holding), "an unknown 802 cannot use arm-only resume");
  }
  FakeSink other_sink;
  OutletCore wrong_sink(202, true, other_sink, 0.2, SinkKind::Stick, true);
  wrong_sink.observe(false, 802, 0, ControllerState::ArmsOnly);
  wrong_sink.packet(operation(IpcKind::Resume, 106), t + 10 * kMs, reply);
  check(!(reply.flags & OperationAccepted) && (reply.flags & Holding), "arm-only resume requires the official sink");

  // Output failures are reported to the process, which decides how to stop.
  FakeSink broken; broken.accept_write = false;
  OutletCore failing(101, false, broken, 0.2);
  failing.packet(command(1), t, reply);
  check(!failing.flush(t), "a refused write is reported");
  FakeSink mute; mute.accept_neutral = false;
  OutletCore silent(102, false, mute, 0.2);
  silent.packet(command(1), t, reply);
  check(silent.flush(t) && !silent.neutralFailed(), "write accepted");
  silent.stop();
  check(silent.neutralFailed() && mute.neutrals == 1, "a refused neutral output is reported");
  std::cout << "outlet_core checks=" << checks << "\n";
}
