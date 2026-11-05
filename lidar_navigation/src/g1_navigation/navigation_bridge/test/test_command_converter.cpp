#include "navigation_bridge/command_converter.hpp"

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

using plan_interfaces::msg::CmdVelOri;
using navigation_bridge::EncoderConfig;
using navigation_bridge::convert;

static double decodeAxis(float axis, double scale, double deadband)
{
  if (axis == 0.0F) {
    return 0.0;
  }
  return std::copysign((std::abs(axis) - deadband) / (1.0 - deadband) * scale, axis);
}

TEST(CommandConverter, EncodesBodyVelocityWithInverseDeadband)
{
  EncoderConfig config;
  CmdVelOri message;
  message.v_x = 0.4;
  message.v_y = -0.2;
  message.v_yaw = 0.3;
  message.ori_yaw = 1.2;
  const auto encoded = convert(message, config);
  ASSERT_TRUE(encoded.has_value());
  EXPECT_NEAR(decodeAxis(encoded->ly, config.forward_speed_mps, config.deadband), 0.4, 1e-6);
  EXPECT_NEAR(decodeAxis(encoded->lx, config.lateral_speed_mps, config.deadband), 0.2, 1e-6);
  EXPECT_NEAR(decodeAxis(encoded->rx, config.yaw_speed_rad_s, config.deadband), -0.3, 1e-6);
}

TEST(CommandConverter, DoesNotRotateByOriYaw)
{
  EncoderConfig config;
  CmdVelOri message;
  message.v_x = 0.4;
  message.ori_yaw = 3.14159265358979323846 / 2.0;
  const auto encoded = convert(message, config);
  ASSERT_TRUE(encoded.has_value());
  EXPECT_NEAR(decodeAxis(encoded->ly, config.forward_speed_mps, config.deadband), 0.4, 1e-6);
  EXPECT_NEAR(decodeAxis(encoded->lx, config.lateral_speed_mps, config.deadband), 0.0, 1e-6);
}

TEST(CommandConverter, RejectsNonFiniteInput)
{
  EncoderConfig config;
  CmdVelOri message;
  message.v_x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(convert(message, config).has_value());
}
