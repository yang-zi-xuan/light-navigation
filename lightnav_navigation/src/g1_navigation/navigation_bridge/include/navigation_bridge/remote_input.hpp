#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace navigation_bridge
{
enum class RemoteSource : std::size_t {WirelessController = 0, LowState = 1, Count = 2};

struct RemoteInput
{
  float lx{0}, ly{0}, rx{0}, ry{0};
  std::uint16_t keys{0};
};

// G1 LowState.wireless_remote uses the Unitree 40-byte handheld layout:
// buttons at byte 2; lx/rx/ry/L2/ly float32 values at bytes 4/8/12/16/20.
inline RemoteInput decodeG1Remote(const std::array<std::uint8_t, 40> &bytes)
{
  const auto read_float = [&bytes](std::size_t offset) {
      std::uint32_t bits = 0;
      for (std::size_t i = 0; i < 4; ++i) bits |= std::uint32_t(bytes[offset + i]) << (8 * i);
      float value;
      static_assert(sizeof(value) == sizeof(bits), "Handheld requires float32");
      std::memcpy(&value, &bits, sizeof(value));
      return value;
    };
  return {read_float(4), read_float(20), read_float(8), read_float(12),
    static_cast<std::uint16_t>(std::uint16_t(bytes[2]) | (std::uint16_t(bytes[3]) << 8))};
}
}  // namespace navigation_bridge
