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

  // Handheld input wins at once and holds automatic output through cancellation.
  core.remote({0, .4F, 0, 0, 0}, RemoteSource::WirelessController, t + 600 * kMs);
  check(sink.neutrals == 2, "handheld input forces a neutral output");
  core.packet(command(30), t + 610 * kMs, reply);
  check(core.flush(t + 610 * kMs) && sink.written.size() == 2, "commands are dropped during a takeover");
  check(core.packet(operation(IpcKind::Status, 78), t + 610 * kMs, reply) &&
        (reply.flags & ManualLatched) && (reply.flags & ManualCancelPending) && !(reply.flags & Ready) &&
        reply.reason == GateReason::Manual && reply.manual_takeover_id == t + 600 * kMs,
        "takeover is reported");
  check(core.packet(operation(IpcKind::Resume, 79), t + 620 * kMs, reply) && !(reply.flags & OperationAccepted),
        "resume cannot override an active handheld");
  core.remote({}, RemoteSource::WirelessController, t + 700 * kMs);
  core.packet(command(31), t + 710 * kMs, reply);
  check(core.flush(t + 710 * kMs) && sink.written.size() == 2, "release without cancellation drops old commands");
  check(core.packet(operation(IpcKind::ManualCancelAck, t + 600 * kMs), t + 711 * kMs, reply) &&
        (reply.flags & OperationAccepted) && (reply.flags & Ready) && !(reply.flags & ManualCancelPending),
        "matching cancellation acknowledgement releases the outlet");
  check(core.flush(t + 712 * kMs) && sink.written.size() == 2, "the cancelled trajectory is never replayed");
  core.packet(command(32), t + 713 * kMs, reply);
  check(core.flush(t + 713 * kMs) && sink.written.size() == 3, "a new automatic command can proceed");

  // A handheld sample arriving between admission and the write still wins.
  core.packet(command(33), t + 720 * kMs, reply);
  core.remote({.5F, 0, 0, 0, 0}, RemoteSource::LowState, t + 721 * kMs);
  core.remote({}, RemoteSource::LowState, t + 722 * kMs);
  core.packet(operation(IpcKind::ManualCancelAck, t + 721 * kMs), t + 723 * kMs, reply);
  check(core.flush(t + 724 * kMs) && sink.written.size() == 3, "even a takeover inside one drain discards queued output");

  // Explicit pause holds neutral until resume.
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
