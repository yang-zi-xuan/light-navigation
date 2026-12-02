#pragma once
#include "robomimic/runtime.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <tuple>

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
    std::array<std::string, std::tuple_size<Joints>::value> motorNames_{};
    std::optional<std::size_t> stepLimiter_;
    float speed_ = 0, bestRemaining_ = 0;
    double startTime_ = 0, lastTime_ = 0, lastProgress_ = 0, settledSince_ = -1, deadline_ = 0;
    bool settled_ = false;

    [[noreturn]] void reportFailure(const char* message, const State& state,
                                    const Joints& lastReference, double time) const {
        const auto farthest = farthestJoint(state.q);
        std::size_t fastest = 0;
        for (std::size_t j = 1; j < target_.size(); ++j) {
            if (std::abs(state.dq[j]) > std::abs(state.dq[fastest])) fastest = j;
        }
        const bool settling = lastReference == target_;
        std::ostringstream out;
        out << message << std::fixed << std::setprecision(4)
            << " elapsed_s=" << time - startTime_ << " no_progress_s=" << time - lastProgress_
            << " phase=" << (settling ? "settling" : stepLimiter_ ? "lead_limited" : "moving")
            << " step_age_s=" << time - lastTime_;
        const auto appendJoint = [&](std::size_t j) {
            out << (motorNames_[j].empty() ? std::to_string(j) : motorNames_[j])
                << "(target_rad=" << target_[j] << " reference_rad=" << lastReference[j]
                << " measured_rad=" << state.q[j] << " velocity_rad_s=" << state.dq[j] << ')';
        };
        out << " step_limiter=";
        if (stepLimiter_) appendJoint(*stepLimiter_);
        else out << "none";
        out << " max_target_error_joint=";
        appendJoint(farthest);
        if (settling) {
            out << " max_speed_joint=";
            appendJoint(fastest);
        }
        throw std::runtime_error(out.str());
    }

public:
    StartupPoseTransition() = default;
    explicit StartupPoseTransition(const Json& motorNames)
        : motorNames_(motorNames.get<decltype(motorNames_)>()) {}

    std::optional<std::size_t> stepLimiter() const { return stepLimiter_; }
    std::size_t farthestJoint(const Joints& measured) const {
        std::size_t worst = 0;
        for (std::size_t j = 1; j < target_.size(); ++j)
            if (std::abs(target_[j] - measured[j]) > std::abs(target_[worst] - measured[worst]))
                worst = j;
        return worst;
    }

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
        startTime_ = lastTime_ = lastProgress_ = time;
        stepLimiter_.reset();
        settledSince_ = -1;
        settled_ = false;
        deadline_ = time + stallTimeout + 2 * bestRemaining_ / maxSpeed;
    }

    Joints advance(const State& state, double time) {
        if (!(time <= deadline_)) reportFailure("SONIC startup pose timed out", state, command_, time);
        const auto lastReference = command_;
        const float dt = static_cast<float>(std::clamp(time - lastTime_, 0., .02));
        lastTime_ = time;
        const float lead = distance(state.q, command_);
        require(lead <= maxTrackingError, "SONIC startup joint feedback left the commanded path");
        const float remaining = distance(command_, target_);
        stepLimiter_.reset();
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
                const float jointFraction = std::max(0.f, (limit - command_[j]) / delta);
                if (jointFraction < fraction) {
                    fraction = jointFraction;
                    stepLimiter_ = j;
                }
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
        if (!(time - lastProgress_ <= stallTimeout))
            reportFailure("SONIC startup pose stalled before settling", state, lastReference, time);
        return command_;
    }

    bool settled() const { return settled_; }
};
}
