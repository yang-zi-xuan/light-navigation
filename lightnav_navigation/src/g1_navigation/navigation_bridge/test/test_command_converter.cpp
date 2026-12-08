#include "navigation_bridge/command_converter.hpp"
#include "command_range.hpp"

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

TEST(CommandConverter, PhysicalVelocitiesMatchHandheldAcrossPolicyChanges)
{
  const CommandRange blind{0.9F, 0.8F, 0.45F, 2.0F}, perception{0.9F, 0.6F, 0.5F, 1.57F};
  const CommandRange other{1.0F, 0.5F, 0.8F, 1.5F};
  CommandRange wire;
  for (const auto &policy : {blind, perception, other}) wire.include(policy);
  const EncoderConfig encoder{0.15, wire.forward, wire.backward, wire.lateral, wire.yaw};
  CmdVelOri message;
  for (const auto &policy : {blind, perception, other}) {
    for (float axis : {-1.f, -0.6f, 0.f, 0.77f, 1.f}) {
      const auto manual = stickVelocity(axis, -axis, axis, policy, encoder.deadband);
      message.v_x = manual[0];
      message.v_y = manual[1];
      message.v_yaw = manual[2];
      const auto axes = convert(message, encoder);
      ASSERT_TRUE(axes);
      const auto automatic = navigationStickVelocity(axes->ly, axes->lx, axes->rx, wire, policy, encoder.deadband);
      for (size_t i = 0; i < manual.size(); ++i) EXPECT_NEAR(automatic[i], manual[i], 1e-6);
    }
    // Simulate a command produced just before an operator selects a slower policy.
    message.v_x = -wire.backward;
    message.v_y = wire.lateral;
    message.v_yaw = wire.yaw;
    const auto axes = convert(message, encoder);
    ASSERT_TRUE(axes);
    const auto automatic = navigationStickVelocity(axes->ly, axes->lx, axes->rx, wire, policy, encoder.deadband);
    EXPECT_NEAR(automatic[0], -policy.backward, 1e-6);
    EXPECT_NEAR(automatic[1], policy.lateral, 1e-6);
    EXPECT_NEAR(automatic[2], policy.yaw, 1e-6);
  }
}

TEST(CommandConverter, DisablingLateralTravelPreservesForwardAndYaw)
{
  const EncoderConfig encoder{0.15, 1.0, 0.7, 0.0, 2.0};
  CmdVelOri message;
  message.v_x = -0.7;
  message.v_y = 0.4;
  message.v_yaw = 2.0;
  const auto axes = convert(message, encoder);
  ASSERT_TRUE(axes);
  EXPECT_NEAR(axes->ly, -1.0, 1e-6);
  EXPECT_EQ(axes->lx, 0.0F);
  EXPECT_NEAR(axes->rx, -1.0, 1e-6);
}

TEST(CommandConverter, RetainsFullPlanarSpeedAtEveryAngle)
{
  constexpr double speed = 1.2;
  const EncoderConfig config;
  for (double angle : {0.0, 0.4, 1.5707963267948966, 2.4, 3.141592653589793, -1.1}) {
    CmdVelOri message;
    message.v_x = speed * std::cos(angle);
    message.v_y = speed * std::sin(angle);
    const auto axes = convert(message, config);
    ASSERT_TRUE(axes.has_value());
    const double vx = decodeAxis(axes->ly, speed, config.deadband);
    const double vy = -decodeAxis(axes->lx, speed, config.deadband);
    EXPECT_NEAR(vx, message.v_x, 1e-6);
    EXPECT_NEAR(vy, message.v_y, 1e-6);
    EXPECT_NEAR(std::hypot(vx, vy), speed, 1e-6);
  }
}
