#pragma once
#include "common/enumClass.h"
#include <cstdint>

constexpr uint16_t kSonicButtonChord = (1 << 1) | (1 << 11);
constexpr uint16_t kSonicPlannerChord = (1 << 1) | (1 << 13);

inline UserCommand roboMimicButtons(uint16_t keys) {
    if (keys & (1 << 6)) return UserCommand::PASSIVE;
    if (keys & (1 << 2)) return UserCommand::START;
    if ((keys & kSonicPlannerChord) == kSonicPlannerChord) return UserCommand::SONIC_PLANNER;
    if ((keys & kSonicButtonChord) == kSonicButtonChord) return UserCommand::SONIC_BUTTON;
    return UserCommand::NONE;
}
