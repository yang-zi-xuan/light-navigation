#pragma once

#include "robomimic/runtime.h"

namespace rm {
// Headless G1 dynamics with sole contacts on a flat floor.
class ShadowPhysics {
public:
    ShadowPhysics(const Json& config, const Joints& initial);
    State state() const;
    void advance(const Output& command);

private:
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    std::array<int, 29> joints_{};
    PreviousCommand previousCommand_;
    int substeps_ = 0;
};
}
