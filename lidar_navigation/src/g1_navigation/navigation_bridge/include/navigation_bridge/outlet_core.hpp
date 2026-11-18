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
  // observed_controller: the sink reports whether its controller can walk, and
  // output stays held until the first report says so.
  OutletCore(std::uint64_t boot_id, bool fusion, OutletSink &sink, double timeout_s,
    SinkKind kind = SinkKind::Stick, bool observed_controller = false)
  : gate_(boot_id, fusion), sink_(sink), timeout_ns_(static_cast<std::int64_t>(timeout_s * 1e9)),
    awaiting_first_(observed_controller)
  {
    output_.sink = static_cast<std::uint8_t>(kind);
    output_.walking = observed_controller ? 0 : 1;
    output_.state = static_cast<std::uint8_t>(
      observed_controller ? ControllerState::Unknown : ControllerState::Unobserved);
    gate_.setHolding(observed_controller);
  }

  // The controller's state as last seen by the sink. A controller that stops
  // walking holds the outlet until the operator resumes; one that was already
  // walking when this outlet first saw it needs no resume.
  void observe(bool walking, int fsm_id, int fsm_mode, ControllerState state)
  {
    output_.walking = walking ? 1 : 0;
    output_.state = static_cast<std::uint8_t>(state);
    output_.fsm_id = static_cast<std::int16_t>(fsm_id); output_.fsm_mode = static_cast<std::int16_t>(fsm_mode);
    if (!walking) {
      gate_.setHolding(true); pending_ = false; neutral();
    } else if (awaiting_first_) {
      gate_.setHolding(false);
    }
    awaiting_first_ = false;
  }
  const IpcOutput &output() const {return output_;}

  void inhibitArmVelocity(bool inhibit)
  {
    arm_velocity_inhibited_ = inhibit;
    if (inhibit) {
      pending_ = false;
      neutral();
    }
  }

  void holdForResume()
  {
    gate_.setHolding(true);
    pending_ = false;
    neutral();
  }

  IpcStatus status(std::int64_t now, std::uint64_t sequence = 0, bool accepted = false)
  {
    auto reply = gate_.status(now, sequence, accepted);
    reply.sink = output_.sink; reply.controller_state = output_.state;
    reply.fsm_id = output_.fsm_id; reply.fsm_mode = output_.fsm_mode;
    if (arm_velocity_inhibited_) {
      reply.flags = (reply.flags & ~Ready) | ArmVelocityInhibited;
      if (reply.reason == GateReason::Ready) reply.reason = GateReason::Holding;
    }
    return reply;
  }

  // A handheld sample from either source: physical input wins at once.
  void remote(const RemoteInput &input, RemoteSource source, std::int64_t now)
  {
    gate_.remote(input, source, now);
    if (!gate_.ready(now)) neutral();
  }

  // One valid IPC packet of the current drain. True when `reply` must be sent
  // back to the peer; velocity commands are never answered.
  bool packet(const IpcCommand &packet, std::int64_t now, IpcStatus &reply)
  {
    bool accepted = false;
    if (packet.kind == IpcKind::Resume && !arm_velocity_inhibited_) {
      if (output_.sink == static_cast<std::uint8_t>(SinkKind::Loco) &&
          output_.state == static_cast<std::uint8_t>(ControllerState::ArmsOnly)) {
        // Explicit operator resume may clear a pause/takeover for arm control,
        // while the velocity gate remains closed throughout every output step.
        // The caller holds the output lock across this whole operation.
        gate_.setHolding(false);
        accepted = gate_.resume(now);
        gate_.setHolding(true);
      } else {
        // Only the operator ends a controller hold, and only once it can walk again.
        if (output_.walking) gate_.setHolding(false);
        accepted = gate_.resume(now);
      }
    }
    else if (packet.kind == IpcKind::Pause) {
      gate_.setEnabled(false); pending_ = false; neutral(); accepted = true;
    } else if (packet.kind == IpcKind::Enable && !arm_velocity_inhibited_) {
      gate_.setEnabled(true); accepted = true;
    } else if (packet.kind == IpcKind::Clear) {
      pending_ = false; neutral(); accepted = true;
    } else if (packet.kind == IpcKind::Command && !arm_velocity_inhibited_ &&
        packet.sequence > last_sequence_ && gate_.accept(packet, now)) {
      last_sequence_ = packet.sequence;
      newest_ = {packet.lx, packet.ly, packet.rx, packet.ry, packet.keys};
      pending_ = true; accepted = true;
    }
    if (packet.kind == IpcKind::Command) return false;
    reply = status(now, packet.sequence, accepted);
    return true;
  }

  // End of a drain: forward the newest admitted command. False when the sink
  // refused it. The handheld or a pause can change priority while draining.
  bool flush(std::int64_t now)
  {
    if (!pending_) return true;
    pending_ = false;
    gate_.tick(now);
    if (arm_velocity_inhibited_ || !gate_.ready(now)) return true;
    if (!sink_.write(newest_)) return false;
    last_output_ns_ = now; neutral_sent_ = false;
    return true;
  }

  // Every loop turn: neutral while the gate is closed or once commands stop arriving.
  void tick(std::int64_t now)
  {
    gate_.tick(now);
    if (arm_velocity_inhibited_ || !gate_.ready(now) ||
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
  IpcOutput output_;
  std::int64_t timeout_ns_, last_output_ns_{0};
  std::uint64_t last_sequence_{0};
  OutletAxes newest_;
  bool pending_{false}, neutral_sent_{true}, neutral_failed_{false}, awaiting_first_{false};
  bool arm_velocity_inhibited_{false};
};
}  // namespace navigation_bridge
