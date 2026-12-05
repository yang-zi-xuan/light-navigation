#pragma once

#include <cmath>
#include <cstdint>

namespace navigation_bridge
{

constexpr std::uint32_t kIpcMagic = 0x47314E42U;
constexpr std::uint16_t kIpcVersion = 4U;
enum class IpcKind : std::uint16_t {Command = 1, Status = 2, Resume = 3, Pause = 4, ManualCancelAck = 14};
enum StatusFlag : std::uint32_t {
  Fusion = 1U, ManualLatched = 2U, RemoteActive = 4U, RemoteFresh = 8U,
  Ready = 16U, OperationAccepted = 32U, Paused = 64U,
  ManualCancelSupported = 128U, ManualCancelPending = 256U
};
enum class GateReason : std::uint32_t {
  Ready = 0, Manual = 1, Paused = 2, InvalidRemote = 3, AwaitingManualCancellation = 4
};
enum class SinkKind : std::uint8_t {None = 0, Stick = 1};
enum class ControllerState : std::uint8_t {Unknown = 0, Unobserved = 5};

struct IpcCommand
{
  std::uint32_t magic{kIpcMagic};
  std::uint16_t version{kIpcVersion};
  IpcKind kind{IpcKind::Command};
  std::uint32_t size{48U};
  std::uint32_t reserved{0U};
  std::uint64_t sequence{0U};
  float lx{0.0F};
  float ly{0.0F};
  float rx{0.0F};
  float ry{0.0F};
  std::uint16_t keys{0U};
  std::uint16_t reserved2{0U};
  std::uint32_t reserved3{0U};
};

struct IpcStatus
{
  std::uint32_t magic{kIpcMagic};
  std::uint16_t version{kIpcVersion};
  std::uint16_t size{64U};
  std::uint64_t boot_id{0U};
  std::uint64_t control_epoch{0U};
  std::uint64_t reply_sequence{0U};
  std::uint32_t flags{0U};
  GateReason reason{GateReason::Ready};
  // This slot was the latest remote sample time in version 4. The capability
  // flag distinguishes the sticky takeover marker without changing the ABI.
  std::uint64_t manual_takeover_id{0};
  std::int64_t monotonic_ns{0};
  std::uint8_t sink{0};
  std::uint8_t controller_state{0};
  std::uint16_t reserved2{0};
  std::uint32_t reserved3{0};
};
static_assert(sizeof(IpcCommand) == 48U, "Unexpected navigation bridge IPC ABI");
static_assert(sizeof(IpcStatus) == 64U, "Unexpected status IPC ABI");

inline bool validIpcCommand(const IpcCommand &command)
{
  if (command.magic != kIpcMagic || command.version != kIpcVersion ||
      command.size != sizeof(IpcCommand)) return false;
  return (command.kind == IpcKind::Command || command.kind == IpcKind::Status ||
          command.kind == IpcKind::Resume || command.kind == IpcKind::Pause ||
          command.kind == IpcKind::ManualCancelAck) &&
         std::isfinite(command.lx) && std::isfinite(command.ly) &&
         std::isfinite(command.rx) && std::isfinite(command.ry) &&
         std::abs(command.lx) <= 1 && std::abs(command.ly) <= 1 &&
         std::abs(command.rx) <= 1 && std::abs(command.ry) <= 1;
}

inline bool validIpcStatus(const IpcStatus &status)
{
  return status.magic == kIpcMagic && status.version == kIpcVersion &&
    status.size == sizeof(status) && status.sink <= static_cast<std::uint8_t>(SinkKind::Stick) &&
    (status.controller_state == static_cast<std::uint8_t>(ControllerState::Unknown) ||
     status.controller_state == static_cast<std::uint8_t>(ControllerState::Unobserved));
}

inline const char *gateReasonName(GateReason reason)
{
  switch (reason) {
    case GateReason::Ready: return "ready";
    case GateReason::Manual: return "manual_takeover";
    case GateReason::Paused: return "explicit_pause";
    case GateReason::InvalidRemote: return "invalid_handheld";
    case GateReason::AwaitingManualCancellation: return "manual_cancel_pending";
  }
  return "unknown";
}

inline const char *controllerStateName(std::uint8_t state)
{
  return state == static_cast<std::uint8_t>(ControllerState::Unobserved) ? "unobserved" : "unknown";
}

inline const char *sinkName(std::uint8_t sink)
{
  return sink == static_cast<std::uint8_t>(SinkKind::Stick) ? "stick" : "none";
}
}  // namespace navigation_bridge
