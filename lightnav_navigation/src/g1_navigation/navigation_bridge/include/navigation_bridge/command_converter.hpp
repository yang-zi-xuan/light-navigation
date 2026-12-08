#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>

#include "plan_interfaces/msg/cmd_vel_ori.hpp"

namespace navigation_bridge
{

struct EncoderConfig
{
  double deadband{0.15};
  double forward_speed_mps{1.2};
  double backward_speed_mps{1.2};
  double lateral_speed_mps{1.2};
  double yaw_speed_rad_s{1.57};
};

struct EncodedCommand
{
  float lx{0.0F};
  float ly{0.0F};
  float rx{0.0F};
  float ry{0.0F};
  unsigned short keys{0U};
};

inline bool finite(double value)
{
  return std::isfinite(value);
}

inline float encodeAxis(double value, double positive_scale, double negative_scale, double deadband)
{
  const double scale = value >= 0.0 ? positive_scale : negative_scale;
  if (!finite(value) || !finite(scale) || scale <= 0.0 || !finite(deadband) ||
      deadband < 0.0 || deadband >= 1.0)
  {
    return 0.0F;
  }
  const double normalized = std::clamp(value / scale, -1.0, 1.0);
  if (std::abs(normalized) <= 1e-12) {
    return 0.0F;
  }
  const double magnitude = deadband + std::abs(normalized) * (1.0 - deadband);
  return static_cast<float>(std::copysign(std::min(magnitude, 1.0), normalized));
}

inline bool validConfig(const EncoderConfig &config)
{
  return finite(config.deadband) && config.deadband >= 0.0 && config.deadband < 1.0 &&
         finite(config.forward_speed_mps) && config.forward_speed_mps >= 0.0 &&
         finite(config.backward_speed_mps) && config.backward_speed_mps >= 0.0 &&
         finite(config.lateral_speed_mps) && config.lateral_speed_mps >= 0.0 &&
         finite(config.yaw_speed_rad_s) && config.yaw_speed_rad_s >= 0.0;
}

inline std::optional<EncodedCommand> convert(const plan_interfaces::msg::CmdVelOri &input,
                                             const EncoderConfig &config)
{
  if (!validConfig(config) || !finite(input.v_x) || !finite(input.v_y) ||
      !finite(input.v_yaw) || !finite(input.ori_yaw))
  {
    return std::nullopt;
  }

  EncodedCommand output;
  output.ly = encodeAxis(input.v_x, config.forward_speed_mps, config.backward_speed_mps, config.deadband);
  // Unitree WirelessController lx is positive to the robot's right. CmdVelOri v_y is left-positive.
  output.lx = encodeAxis(-input.v_y, config.lateral_speed_mps, config.lateral_speed_mps, config.deadband);
  // Unitree WirelessController rx is positive to the robot's right. v_yaw is left-positive.
  output.rx = encodeAxis(-input.v_yaw, config.yaw_speed_rad_s, config.yaw_speed_rad_s, config.deadband);
  return output;
}

}  // namespace navigation_bridge
