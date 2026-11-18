#pragma once

#include "navigation_bridge/arm_kinematics.hpp"

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace navigation_bridge::arm {

// Static gravity compensation for the upper body from the G1 + Inspire DFQ URDF.
// SDK joints move with feedback, while fingers use the URDF neutral configuration.
class ArmGravity {
public:
  static ArmGravity load(const std::string &path,const Model &motion_model);
  bool compute(const Config &q,const std::array<double,4> &pelvis_attitude,Config &tau) const;

private:
  struct Segment {
    std::size_t parent{0};
    int motor{-1};
    Vec3 origin{},axis{},com{};
    Mat3 rotation{};
    double mass{0.0};
    std::vector<int> arm_ancestors;
  };

  std::vector<Segment> segments_;
};

}  // namespace navigation_bridge::arm
