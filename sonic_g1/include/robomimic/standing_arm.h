#pragma once
#include "robomimic/runtime.h"

namespace rm {
struct StandingArmLimits {
    double radius = .05, speed = .04, rotation = .10;
    double positionTolerance = .005, orientationTolerance = .04;
    bool simultaneous = false;
    bool fromSiteRecord = false;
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
    // Preflight the complete route. Waypoints exclude measured and end at fixed.
    std::vector<Joints> planStartup(const Joints& measured, const Joints& fixed);
    // Retain measured clearance progress independently of the command lead.
    void checkStartup(const Joints& measured, const Joints& commanded);
};
}
