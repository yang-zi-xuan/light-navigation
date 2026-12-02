#pragma once
#include "robomimic/runtime.h"

namespace rm {
struct StandingArmLimits {
    double radius, speed, rotation, positionTolerance, orientationTolerance;
    bool simultaneous = false;
};

StandingArmLimits loadStandingArmLimits(const std::string& path, const std::string& config,
                                        const std::string& geometry, const std::string& effector,
                                        const std::string& backend);

class StandingClearance {
    struct Impl;
    std::unique_ptr<Impl> impl_;
public:
    StandingClearance(const std::string& geometry, const std::string& effector, const Json& motorNames);
    ~StandingClearance();
    void check(const Joints& measured, const Joints& commanded) const;
};
}
