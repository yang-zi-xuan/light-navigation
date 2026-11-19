#pragma once

#include <cmath>
#include <cstdint>

namespace navigation_bridge
{

constexpr std::uint32_t kIpcMagic = 0x47314E42U;
constexpr std::uint16_t kIpcVersion = 4U;
enum class IpcKind : std::uint16_t {
  Command = 1, Status = 2, Resume = 3, Pause = 4, Enable = 5, Clear = 6,
  ArmReserve = 7, ArmEnter = 8, ArmFinish = 9, ArmAbort = 10,
  ArmStep = 11, ArmStepStatus = 12, ArmStepCancel = 13
};
enum StatusFlag : std::uint32_t {
  Fusion = 1U, ManualLatched = 2U, RemoteActive = 4U, RemoteFresh = 8U,
  Ready = 16U, OperationAccepted = 32U, Paused = 64U, Holding = 128U,
  ArmRegularReserved = 256U, ArmVelocityInhibited = 512U,
  ArmStepActive = 1024U, ArmStepFinished = 2048U, ArmStepInterrupted = 4096U,
  ArmStepStopUnconfirmed = 8192U
};
// Only arm-outlet Status datagrams carry this field. Older status clients send zero.
enum class ArmActivity : std::uint16_t {Unreported, Controlling, Inactive};
enum class ArmModePhase : std::uint8_t {Idle, Reserved, Entering, Ready, Restoring, Failed};
enum class ArmModeFailure : std::uint8_t {
  None, UnsupportedMode, Disabled, Unsafe, TelemetryTimeout, Refused, ReadbackTimeout,
  Aborted, UnexpectedMode
};
enum class GateReason : std::uint32_t {
  Ready = 0, Manual = 1, Paused = 2, InvalidRemote = 3, Holding = 4
};

struct IpcCommand
{
  std::uint32_t magic{kIpcMagic};
  std::uint16_t version{kIpcVersion};
  IpcKind kind{IpcKind::Command};
  std::uint32_t size{48U};
  std::uint32_t reserved{0U}; // arm reservation owner, high bits
  std::uint64_t sequence{0U};
  float lx{0.0F};
  float ly{0.0F};
  float rx{0.0F};
  float ry{0.0F};
  std::uint16_t keys{0U};
  std::uint16_t reserved2{0U};
  std::uint32_t reserved3{0U}; // arm reservation owner, low bits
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
  std::int64_t remote_monotonic_ns{0};
  std::int64_t monotonic_ns{0};
  // Output sink actually in use and the official controller's state machine.
  std::uint8_t sink{0};
  std::uint8_t controller_state{0};
  std::uint16_t reserved2{0}; // arm phase in low byte, failure in high byte
  std::int16_t fsm_id{0};
  std::int16_t fsm_mode{0};
};
static_assert(sizeof(IpcCommand) == 48U, "Unexpected navigation bridge IPC ABI");
static_assert(sizeof(IpcStatus) == 64U, "Unexpected status IPC ABI");
// Fields that describe what the outlet is currently driving.
enum class SinkKind : std::uint8_t {None = 0, Stick = 1, Loco = 2};
// What an observing sink last learned about its controller. Unobserved: a sink
// that cannot see its consumer (the joystick topic of the custom policy).
enum class ControllerState : std::uint8_t {
  Unknown = 0, Walking = 1, NotWalking = 2, Released = 3, Unreachable = 4, Unobserved = 5,
  // A controller mode configured to permit stationary arm access only.
  ArmsOnly = 6
};
struct IpcOutput
{
  std::uint8_t sink{0};
  std::uint8_t walking{0};
  std::uint8_t state{0};
  std::int16_t fsm_id{0};
  std::int16_t fsm_mode{0};
};

inline bool isArmModeCommand(IpcKind kind)
{
  return kind >= IpcKind::ArmReserve && kind <= IpcKind::ArmAbort;
}

inline bool isArmStepCommand(IpcKind kind)
{
  return kind >= IpcKind::ArmStep && kind <= IpcKind::ArmStepCancel;
}

inline bool validArmStepTarget(const IpcCommand &p)
{
  // Body-relative metres forward / left, and degrees counter-clockwise.
  // Permit the representational error incurred by packing valid doubles as floats.
  const double length = std::hypot(static_cast<double>(p.lx), static_cast<double>(p.ly));
  return std::isfinite(length) && length <= 0.10000001 && std::isfinite(p.rx) &&
    std::abs(p.rx) <= 10 && (length > 0 || p.rx != 0);
}

// After admission at 501/0, this controller also reports 501/1 while driving the arms.
constexpr bool isRegularArmOperatingMode(int fsm_id, int fsm_mode)
{
  return fsm_id == 501 && (fsm_mode == 0 || fsm_mode == 1);
}

constexpr int kWalkRunFsmId = 802;

constexpr bool isWalkRunOperatingMode(int fsm_id, int fsm_mode)
{
  return fsm_id == kWalkRunFsmId && fsm_mode == 0;
}

inline std::uint64_t armModeOwner(const IpcCommand &command)
{
  return (static_cast<std::uint64_t>(command.reserved) << 32U) | command.reserved3;
}

inline bool validIpcCommand(const IpcCommand &command)
{
  if (command.magic != kIpcMagic || command.version != kIpcVersion ||
      command.size != sizeof(IpcCommand)) return false;
  if (isArmStepCommand(command.kind))
    return armModeOwner(command) && command.sequence && !command.keys && !command.reserved2 &&
      command.ry == 0 && (command.kind == IpcKind::ArmStep ? validArmStepTarget(command) :
        command.lx == 0 && command.ly == 0 && command.rx == 0);
  return (command.kind == IpcKind::Command || command.kind == IpcKind::Status || command.kind == IpcKind::Resume ||
          command.kind == IpcKind::Pause || command.kind == IpcKind::Enable || command.kind == IpcKind::Clear ||
          (isArmModeCommand(command.kind) && armModeOwner(command))) &&
         std::isfinite(command.lx) && std::isfinite(command.ly) && std::isfinite(command.rx) && std::isfinite(command.ry) &&
         std::abs(command.lx) <= 1 && std::abs(command.ly) <= 1 && std::abs(command.rx) <= 1 && std::abs(command.ry) <= 1;
}

inline bool validIpcStatus(const IpcStatus &p)
{
  return p.magic == kIpcMagic && p.version == kIpcVersion && p.size == sizeof(p) &&
         p.sink <= static_cast<std::uint8_t>(SinkKind::Loco) &&
         p.controller_state <= static_cast<std::uint8_t>(ControllerState::ArmsOnly);
}
inline const char *gateReasonName(GateReason reason)
{
  switch (reason) {
    case GateReason::Ready: return "ready";
    case GateReason::Manual: return "manual_takeover";
    case GateReason::Paused: return "explicit_pause";
    case GateReason::InvalidRemote: return "invalid_handheld";
    case GateReason::Holding: return "controller_not_ready";
  }
  return "unknown";
}
inline const char *controllerStateName(std::uint8_t state)
{
  switch (static_cast<ControllerState>(state)) {
    case ControllerState::Walking: return "walking";
    case ControllerState::NotWalking: return "not_walking";
    case ControllerState::Released: return "released";
    case ControllerState::Unreachable: return "unreachable";
    case ControllerState::Unobserved: return "unobserved";
    case ControllerState::ArmsOnly: return "arms_only";
    case ControllerState::Unknown: break;
  }
  return "unknown";
}
inline const char *sinkName(std::uint8_t sink)
{
  switch (static_cast<SinkKind>(sink)) {
    case SinkKind::Stick: return "stick";
    case SinkKind::Loco: return "loco";
    case SinkKind::None: break;
  }
  return "none";
  return "unknown";
}

}  // namespace navigation_bridge
