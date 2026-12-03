#pragma once
#include <array>
#include <cstdint>

namespace rm {
// Last confirmed DDS Write before receipt of LowState, or previous simulation
// step. The commanded positions are already in Unitree motor index order.
struct PreviousCommand {
    std::array<float,29> q{};
    std::uint64_t sequence=0;
    double time=0;
    bool positionMode=false;
};
}
