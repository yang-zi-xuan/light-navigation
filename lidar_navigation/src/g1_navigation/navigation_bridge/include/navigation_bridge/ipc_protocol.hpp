#pragma once

#include <cmath>
#include <cstdint>

namespace navigation_bridge
{

constexpr std::uint32_t kIpcMagic = 0x47314E42U;
constexpr std::uint16_t kIpcVersion = 3U;
enum class IpcKind : std::uint16_t {
  Command = 1, Status = 2, Resume = 3, Pause = 4, Enable = 5, Clear = 6
};
enum StatusFlag : std::uint32_t {
  Fusion = 1U, ManualLatched = 2U, RemoteActive = 4U, RemoteFresh = 8U,
  Ready = 16U, OperationAccepted = 32U, Paused = 64U
};
enum class GateReason : std::uint32_t {
  Ready = 0, Manual = 1, Paused = 2, InvalidRemote = 3
};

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
  std::uint16_t size{56U};
  std::uint64_t boot_id{0U};
  std::uint64_t control_epoch{0U};
  std::uint64_t reply_sequence{0U};
  std::uint32_t flags{0U};
  GateReason reason{GateReason::Ready};
  std::int64_t remote_monotonic_ns{0};
  std::int64_t monotonic_ns{0};
};
static_assert(sizeof(IpcCommand) == 48U, "Unexpected navigation bridge IPC ABI");
static_assert(sizeof(IpcStatus) == 56U, "Unexpected status IPC ABI");

inline bool validIpcCommand(const IpcCommand &command)
{
  return command.magic == kIpcMagic && command.version == kIpcVersion &&
         command.size == sizeof(IpcCommand) &&
         (command.kind == IpcKind::Command || command.kind == IpcKind::Status || command.kind == IpcKind::Resume ||
          command.kind == IpcKind::Pause || command.kind == IpcKind::Enable || command.kind == IpcKind::Clear) &&
         std::isfinite(command.lx) && std::isfinite(command.ly) && std::isfinite(command.rx) && std::isfinite(command.ry) &&
         std::abs(command.lx) <= 1 && std::abs(command.ly) <= 1 && std::abs(command.rx) <= 1 && std::abs(command.ry) <= 1;
}

inline bool validIpcStatus(const IpcStatus &p)
{
  return p.magic == kIpcMagic && p.version == kIpcVersion && p.size == sizeof(p);
}
inline const char *gateReasonName(GateReason reason)
{
  switch (reason) {
    case GateReason::Ready: return "ready";
    case GateReason::Manual: return "manual_takeover";
    case GateReason::Paused: return "explicit_pause";
    case GateReason::InvalidRemote: return "invalid_handheld";
  }
  return "unknown";
}

}  // namespace navigation_bridge
