#pragma once
#include <algorithm>
#include <array>
#include <cmath>

struct CommandRange {
    float forward = 0, backward = 0, lateral = 0, yaw = 0;
    float linear_limit = 0, yaw_limit = 0;

    void include(const CommandRange& range) {
        forward = std::max(forward, range.forward);
        backward = std::max(backward, range.backward);
        lateral = std::max(lateral, range.lateral);
        yaw = std::max(yaw, range.yaw);
    }
};

inline std::array<float, 3> stickVelocity(float ly, float lx, float rx,
                                          const CommandRange& scale, float deadband) {
    const auto axis = [deadband](float input, float full_scale) {
        return std::abs(input) <= deadband ? 0.f :
            std::copysign((std::abs(input) - deadband) / (1 - deadband) * full_scale, input);
    };
    return {axis(ly, ly >= 0 ? scale.forward : scale.backward),
            axis(-lx, scale.lateral), axis(-rx, scale.yaw)};
}

inline std::array<float, 3> navigationStickVelocity(float ly, float lx, float rx,
        const CommandRange& wire, const CommandRange& policy, float deadband) {
    auto command = stickVelocity(ly, lx, rx, wire, deadband);
    command[0] = std::clamp(command[0], -policy.backward, policy.forward);
    command[1] = std::clamp(command[1], -policy.lateral, policy.lateral);
    command[2] = std::clamp(command[2], -policy.yaw, policy.yaw);
    return command;
}
