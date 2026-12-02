#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace g1 {

// The G1 custom controller returns to its default pose on a timed smoothstep.
class DefaultPoseReturn {
    using Angles = std::array<float, 29>;
    Angles from_{}, target_{};
    double began_ = 0, duration_ = 3;

public:
    double begin(const Angles& measured, const Angles& target, double now) {
        from_ = measured;
        target_ = target;
        began_ = now;
        duration_ = 3;
        for (std::size_t i = 0; i < target_.size(); ++i)
            duration_ = std::max(duration_, 1.5 * std::abs(target_[i] - from_[i]) / .3);
        return duration_;
    }

    bool sample(double now, Angles& reference) const {
        const double phase = std::clamp((now - began_) / duration_, 0., 1.);
        const double weight = phase * phase * (3 - 2 * phase);
        for (std::size_t i = 0; i < target_.size(); ++i)
            reference[i] = from_[i] + weight * (target_[i] - from_[i]);
        return phase >= 1;
    }
};

// Convert the legacy PD torque bounds to an allowed position reference.
inline float servoPosition(float q, float dq, float reference, float kp, float kd, float torqueLimit) {
    if (kp <= 0) return reference;
    return std::clamp(reference, q + (-torqueLimit + kd * dq) / kp,
                                 q + ( torqueLimit + kd * dq) / kp);
}

} // namespace g1
