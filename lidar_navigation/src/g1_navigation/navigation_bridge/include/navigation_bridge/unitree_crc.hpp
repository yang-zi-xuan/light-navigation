#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace navigation_bridge
{
// Unitree's low-level CRC covers all complete words before the CRC field.
template <typename Message>
std::uint32_t unitreeCrc32(const Message &message)
{
  std::uint32_t result = 0xffffffff;
  const auto *bytes = reinterpret_cast<const unsigned char *>(&message);
  for (std::size_t i = 0; i < sizeof(message) / 4 - 1; ++i) {
    std::uint32_t word;
    std::memcpy(&word, bytes + i * 4, 4);
    for (std::uint32_t bit = 0x80000000; bit; bit >>= 1) {
      const bool top = result & 0x80000000;
      result <<= 1;
      if (top) result ^= 0x04c11db7;
      if (word & bit) result ^= 0x04c11db7;
    }
  }
  return result;
}
}  // namespace navigation_bridge
