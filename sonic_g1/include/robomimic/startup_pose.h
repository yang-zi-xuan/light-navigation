#pragma once
#include "robomimic/runtime.h"
#include <algorithm>
#include <cmath>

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

class StartupPoseTransition {
    static constexpr float maxSpeed = .4f, acceleration = .8f;
    static constexpr float positionTolerance = .05f, velocityTolerance = .15f;
    static constexpr float maxLead = .08f, maxTrackingError = .18f;
    static constexpr double dwell = .3, stallTimeout = 3.;

    Joints command_{}, target_{};
    float speed_ = 0, bestRemaining_ = 0;
    double lastTime_ = 0, lastProgress_ = 0, settledSince_ = -1, deadline_ = 0;
    bool settled_ = false;

public:
    static float distance(const Joints& a, const Joints& b) {
        float result = 0;
        for (std::size_t i = 0; i < a.size(); ++i)
            result = std::max(result, std::abs(a[i] - b[i]));
        return result;
    }

    static bool atRestAt(const State& state, const Joints& target) {
        return distance(state.q, target) <= positionTolerance &&
               std::all_of(state.dq.begin(), state.dq.end(),
                           [](float v) { return std::abs(v) <= velocityTolerance; });
    }

    void begin(const Joints& measured, const Joints& target, double time) {
        command_ = measured;
        target_ = target;
        speed_ = 0;
        bestRemaining_ = distance(measured, target);
        lastTime_ = lastProgress_ = time;
        settledSince_ = -1;
        settled_ = false;
        deadline_ = time + stallTimeout + 2 * bestRemaining_ / maxSpeed;
    }

    Joints advance(const State& state, double time) {
        require(time <= deadline_, "SONIC startup pose timed out");
        const float dt = static_cast<float>(std::clamp(time - lastTime_, 0., .02));
        lastTime_ = time;
        const float lead = distance(state.q, command_);
        require(lead <= maxTrackingError, "SONIC startup joint feedback left the commanded path");
        const float remaining = distance(command_, target_);
        if (remaining > 0) {
            speed_ = std::min({maxSpeed, speed_ + acceleration * dt,
                               std::sqrt(2 * acceleration * remaining)});
            float fraction = std::min(1.f, speed_ * dt / remaining);
            // Preserve the path direction. If a joint is already lagging, its
            // reference may return toward feedback but must not pull farther away.
            for (std::size_t j = 0; j < target_.size(); ++j) {
                const float delta = target_[j] - command_[j];
                if (delta == 0) continue;
                const float limit = state.q[j] + std::copysign(maxLead, delta);
                fraction = std::min(fraction, std::max(0.f, (limit - command_[j]) / delta));
            }
            if (fraction == 0) speed_ = 0;
            if (fraction >= 1.f) command_ = target_;
            else for (std::size_t j = 0; j < command_.size(); ++j)
                command_[j] += (target_[j] - command_[j]) * fraction;
        } else {
            speed_ = 0;
        }

        const float measuredRemaining = distance(state.q, target_);
        if (bestRemaining_ - measuredRemaining >= .005f) {
            bestRemaining_ = measuredRemaining;
            lastProgress_ = time;
        }
        if (command_ == target_ && atRestAt(state, target_)) {
            if (settledSince_ < 0) settledSince_ = time;
            settled_ = time - settledSince_ >= dwell;
        } else {
            settledSince_ = -1;
            settled_ = false;
        }
        require(time - lastProgress_ <= stallTimeout, "SONIC startup pose stalled before settling");
        return command_;
    }

    bool settled() const { return settled_; }
};
}
