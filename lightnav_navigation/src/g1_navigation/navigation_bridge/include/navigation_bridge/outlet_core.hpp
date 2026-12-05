#pragma once
// The SDK outlet's decisions, without DDS: which IPC packets are admitted, when
// the output goes neutral and what status is reported. The process serializes
// every call with its output lock, so a sink must never block.
#include "navigation_bridge/manual_gate.hpp"

namespace navigation_bridge
{
struct OutletAxes
{
  float lx{0.0F}, ly{0.0F}, rx{0.0F}, ry{0.0F};
  std::uint16_t keys{0U};
};

// Where admitted joystick axes go. Both calls report whether the output took them.
class OutletSink
{
public:
  virtual ~OutletSink() = default;
  virtual bool write(const OutletAxes &axes) = 0;
  virtual bool neutral() = 0;
};

class OutletCore
{
public:
  OutletCore(std::uint64_t boot_id, bool fusion, OutletSink &sink, double timeout_s)
  : gate_(boot_id, fusion), sink_(sink), timeout_ns_(static_cast<std::int64_t>(timeout_s * 1e9)) {}

  // A handheld sample from either source: physical input wins at once.
  void remote(const RemoteInput &input, RemoteSource source, std::int64_t now)
  {
    gate_.remote(input, source, now);
    if (!gate_.ready(now)) {
      pending_ = false;
      neutral();
    }
  }

  // One valid IPC packet of the current drain. True when `reply` must be sent
  // back to the peer; velocity commands are never answered.
  bool packet(const IpcCommand &packet, std::int64_t now, IpcStatus &reply)
  {
    bool accepted = false;
    if (packet.kind == IpcKind::Resume) {
      accepted = gate_.resume(now);
    } else if (packet.kind == IpcKind::ManualCancelAck) {
      accepted = gate_.acknowledgeManualCancellation(packet.sequence, now);
    } else if (packet.kind == IpcKind::Pause) {
      gate_.pause();
      pending_ = false;
      neutral();
      accepted = true;
    } else if (packet.kind == IpcKind::Command && packet.sequence > last_sequence_ &&
        gate_.accept(packet, now)) {
      last_sequence_ = packet.sequence;
      newest_ = {packet.lx, packet.ly, packet.rx, packet.ry, packet.keys};
      pending_ = true; accepted = true;
    }
    if (packet.kind == IpcKind::Command) return false;
    reply = gate_.status(now, packet.sequence, accepted);
    reply.sink = static_cast<std::uint8_t>(SinkKind::Stick);
    reply.controller_state = static_cast<std::uint8_t>(ControllerState::Unobserved);
    return true;
  }

  // End of a drain: forward the newest admitted command. False when the sink
  // refused it. The handheld or a pause can change priority while draining.
  bool flush(std::int64_t now)
  {
    if (!pending_) return true;
    pending_ = false;
    gate_.tick(now);
    if (!gate_.ready(now)) return true;
    if (!sink_.write(newest_)) return false;
    last_output_ns_ = now; neutral_sent_ = false;
    return true;
  }

  // Every loop turn: neutral while the gate is closed or once commands stop arriving.
  void tick(std::int64_t now)
  {
    gate_.tick(now);
    if (!gate_.ready(now) ||
        (last_output_ns_ && now - last_output_ns_ > timeout_ns_)) neutral();
  }

  void stop() {neutral();}
  bool neutralFailed() const {return neutral_failed_;}

private:
  void neutral()
  {
    // Edge-triggered: one neutral output per stop, not a stream of them.
    if (neutral_sent_) return;
    if (!sink_.neutral()) neutral_failed_ = true;
    neutral_sent_ = true;
  }

  ManualGate gate_;
  OutletSink &sink_;
  std::int64_t timeout_ns_, last_output_ns_{0};
  std::uint64_t last_sequence_{0};
  OutletAxes newest_;
  bool pending_{false}, neutral_sent_{true}, neutral_failed_{false};
};
}  // namespace navigation_bridge
