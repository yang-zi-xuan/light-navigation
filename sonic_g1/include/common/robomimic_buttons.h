#pragma once
#include "common/enumClass.h"
#include <cstdint>

constexpr uint16_t kSonicButtonChord = (1 << 1) | (1 << 11);
constexpr uint16_t kSonicPlannerChord = (1 << 1) | (1 << 15); // L1 + D-pad Left
constexpr uint16_t kSonicRearmChord = (1 << 1) | (1 << 13);   // L1 + D-pad Right

inline UserCommand roboMimicButtons(uint16_t keys) {
    if (keys & (1 << 6)) return UserCommand::PASSIVE;
    if (keys & (1 << 2)) return UserCommand::START;
    if ((keys & kSonicPlannerChord) == kSonicPlannerChord) return UserCommand::SONIC_PLANNER;
    if ((keys & kSonicRearmChord) == kSonicRearmChord) return UserCommand::SONIC_REARM;
    if ((keys & kSonicButtonChord) == kSonicButtonChord) return UserCommand::SONIC_BUTTON;
    return UserCommand::NONE;
}

namespace rm {
class ReadyPlannerButton {
    bool held_ = false;
public:
    bool update(bool ready, bool chordHeld) {
        const bool pressed = chordHeld && !held_;
        held_ = chordHeld;
        return ready && pressed;
    }
};
}
