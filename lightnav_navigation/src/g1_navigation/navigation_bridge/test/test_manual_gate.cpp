#include "navigation_bridge/manual_gate.hpp"
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace navigation_bridge;
void check(bool ok, const char *message)
{
  if (!ok) {std::cerr << message << '\n'; std::exit(1);}
}
IpcCommand packet(std::uint64_t sequence = 1)
{
  IpcCommand value; value.sequence = sequence; value.ly = .8F; return value;
}
int main()
{
  constexpr std::int64_t t = 1000000000;
  ManualGate gate(100, true);
  check(gate.ready(t), "no handheld or manager status is required to send a command");
  check(gate.accept(packet(), t), "initial command needs no control epoch, sender or heartbeat");
  check(gate.accept(packet(2), t + 10000000000LL), "elapsed time alone does not expire SDK output permission");
  check(!gate.fresh(t), "absent handheld remains diagnostic information");
  gate.remote(.15F, -.15F, .15F, 0, t);
  check(gate.ready(t), "deadband includes the original 0.15 boundary");
  gate.remote(0, .2F, 0, 0, t + 1);
  check(!gate.ready(t + 1) && !gate.accept(packet(3), t + 1), "actual handheld input wins");
  const auto first = gate.status(t + 1);
  check(first.manual_takeover_id > 0 && (first.flags & ManualCancelPending), "takeover creates a pending ID");
  check(!gate.resume(t + 2), "explicit resume cannot override an active handheld");
  gate.remote(0, 0, 0, 0, t + 3);
  const auto centered = gate.status(t + 3);
  check(!(centered.flags & RemoteActive) && centered.manual_takeover_id == first.manual_takeover_id &&
        centered.reason == GateReason::AwaitingManualCancellation, "takeover survives release between status polls");
  check(!gate.resume(t + 3) && !gate.accept(packet(4), t + 3), "neutral input alone must not resume the old task");
  check(!gate.acknowledgeManualCancellation(0, t + 4) &&
        !gate.acknowledgeManualCancellation(first.manual_takeover_id - 1, t + 4), "invalid ACK keeps the gate closed");
  check(gate.acknowledgeManualCancellation(first.manual_takeover_id, t + 4) &&
        gate.accept(packet(4), t + 4), "matching acknowledgement permits subsequent commands");

  gate.pause();
  check(!gate.ready(t + 5) && !gate.accept(packet(5), t + 5), "explicit pause blocks automatic output");
  gate.tick(t + 30000000000LL);
  check(!gate.ready(t + 30000000000LL), "explicit pause persists without a manager heartbeat");
  gate.pause();
  check(gate.status(t + 30000000000LL).flags & Paused, "repeated pause is a persistent state assignment");
  check(gate.acknowledgeManualCancellation(first.manual_takeover_id, t + 30000000000LL) &&
        !gate.ready(t + 30000000000LL), "duplicate manual acknowledgement must not clear explicit pause");
  check(gate.resume(t + 30000000001LL), "explicit resume requires no expected epoch");
  check(gate.accept(packet(6), t + 30000000002LL), "resume permits ordinary valid commands");

  ManualGate expiry(400, true);
  expiry.remote(.4F, 0, 0, 0, t);
  check(!expiry.ready(t + 500000000), "physical input remains valid through 0.5 second boundary");
  expiry.tick(t + 500000001);
  check(!(expiry.status(t + 500000001).flags & RemoteActive) && !expiry.ready(t + 500000001),
        "sample expiry releases physical priority, while the old trajectory remains held");
  check(expiry.acknowledgeManualCancellation(t, t + 500000001) && expiry.accept(packet(), t + 500000001),
        "matching ACK releases the output hold if the physical sample has expired");
  expiry.remote(0, 0, 0, 1, t + 600000000);
  check(!expiry.ready(t + 600000000), "handheld buttons also take priority");
  expiry.remote(std::numeric_limits<float>::quiet_NaN(), 0, 0, 0, t + 600000001);
  check(!expiry.ready(t + 600000001), "nonfinite handheld samples suppress output");
  check(expiry.status(t + 600000001).reason == GateReason::InvalidRemote, "invalid handheld is reported");
  check(!expiry.acknowledgeManualCancellation(t, t + 600000001), "stale ACK cannot clear a newer takeover");
  check(expiry.acknowledgeManualCancellation(t + 600000000, t + 600000001) && !expiry.ready(t + 600000001),
        "ACK received during active input still keeps the physical gate closed");
  expiry.tick(t + 1100000002);
  check(expiry.ready(t + 1100000002), "invalid physical input does not outlive its bounded sample lifetime");

  ManualGate multi(500, true);
  multi.remote({.5F, 0, 0, 0, 0}, RemoteSource::LowState, t);
  multi.remote({}, RemoteSource::WirelessController, t + 1);
  check(!multi.ready(t + 1), "neutral independent source cannot mask an active LowState sample");
  multi.remote({}, RemoteSource::LowState, t + 2);
  check(multi.acknowledgeManualCancellation(t, t + 2), "close the first cancelled task");
  check(multi.ready(t + 2), "all neutral physical inputs release priority");
  multi.remote({0, .5F, 0, 0, 0}, RemoteSource::WirelessController, t + 3);
  multi.remote({}, RemoteSource::LowState, t + 4);
  check(!multi.ready(t + 4), "neutral high-rate LowState cannot mask wireless input");
  multi.remote({0, 0, 0, 0, 8}, RemoteSource::LowState, t + 5);
  multi.remote({}, RemoteSource::WirelessController, t + 6);
  check(!multi.ready(t + 6), "centering one source cannot release another source's active button");
  multi.remote({}, RemoteSource::LowState, t + 7);
  check(multi.acknowledgeManualCancellation(t + 3, t + 7), "one event covers overlapping active inputs");
  check(multi.ready(t + 7), "both fresh sources centered release priority");
  multi.remote({0, 0, 0, .4F, 0}, RemoteSource::WirelessController, t + 8);
  check(!multi.ready(t + 8), "fourth joystick axis also grants physical priority");
  multi.remote({}, RemoteSource::LowState, t + 300000000);
  multi.tick(t + 500000009);
  check(multi.acknowledgeManualCancellation(t + 8, t + 500000009), "fourth axis takeover can be acknowledged");
  check(multi.ready(t + 500000009) && multi.fresh(t + 500000009),
        "neutral fresh source does not prolong another source's expired input");

  std::array<std::uint8_t, 40> remote_bytes{};
  remote_bytes[2] = 0x04; remote_bytes[3] = 0x08;
  const auto set_float = [&remote_bytes](std::size_t offset, float value) {
      std::uint32_t bits; std::memcpy(&bits, &value, sizeof(bits));
      for (std::size_t i = 0; i < 4; ++i) remote_bytes[offset + i] = (bits >> (8 * i)) & 0xff;
    };
  set_float(4, .25F); set_float(8, -.5F); set_float(12, .75F);
  set_float(16, 99.0F); set_float(20, -1.0F);
  const auto decoded = decodeG1Remote(remote_bytes);
  check(decoded.keys == 0x0804 && decoded.lx == .25F && decoded.rx == -.5F &&
        decoded.ry == .75F && decoded.ly == -1.0F, "G1 handheld byte layout remains unchanged");

  auto invalid = packet(); invalid.ly = std::numeric_limits<float>::infinity();
  check(!validIpcCommand(invalid), "finite axis validation remains");
  auto buttons = packet(); buttons.keys = 1;
  check(!gate.accept(buttons, t), "automatic output does not synthesize handheld buttons");
  for (const auto kind : {IpcKind::Pause, IpcKind::Resume, IpcKind::Status, IpcKind::ManualCancelAck}) {
    auto operation = packet(); operation.kind = kind;
    check(validIpcCommand(operation), "explicit operation is a valid IPC frame");
    check(!gate.accept(operation, t), "operation frames cannot be published as joystick commands");
  }
  for (std::uint16_t kind = 5; kind <= 13; ++kind) {
    auto unsupported = packet();
    unsupported.kind = static_cast<IpcKind>(kind);
    check(!validIpcCommand(unsupported), "retired operation kinds are rejected by the SDK bridge");
  }
  std::cout << "manual takeover acknowledgement and explicit pause tests passed\n";
}
