#include "point_lio_enhance/imu_conversion.hpp"
#include <gtest/gtest.h>

TEST(ImuConversion, PreservesSamplingAndAngularFieldsWhileConvertingAcceleration)
{
    sensor_msgs::msg::Imu msg;
    msg.header.stamp.sec = 1793277000;
    msg.header.stamp.nanosec = 123456789;
    msg.header.frame_id = "livox_frame";
    msg.linear_acceleration.x = -0.25;
    msg.linear_acceleration.y = 0.5;
    msg.linear_acceleration.z = 1.0;
    msg.angular_velocity.x = 0.1;
    msg.angular_velocity.y = -0.2;
    msg.angular_velocity.z = 0.3;
    msg.orientation.x = 0.0;
    msg.orientation.y = 0.0;
    msg.orientation.z = 0.0;
    msg.orientation.w = 0.0;
    msg.linear_acceleration_covariance = {{0.1, 0.02, 0.03, 0.04, 0.2, 0.05, 0.06, 0.07, 0.3}};
    msg.angular_velocity_covariance.fill(0.01);
    const auto before = msg;
    constexpr double scale = 9.7947;
    point_lio_enhance::convertImuToSi(msg, scale);
    EXPECT_EQ(msg.header, before.header);
    EXPECT_EQ(msg.angular_velocity, before.angular_velocity);
    EXPECT_EQ(msg.angular_velocity_covariance, before.angular_velocity_covariance);
    EXPECT_DOUBLE_EQ(msg.linear_acceleration.x, -0.25 * scale);
    EXPECT_DOUBLE_EQ(msg.linear_acceleration.y, 0.5 * scale);
    EXPECT_DOUBLE_EQ(msg.linear_acceleration.z, scale);
    for (std::size_t i = 0; i < 9; ++i)
        EXPECT_DOUBLE_EQ(msg.linear_acceleration_covariance[i], before.linear_acceleration_covariance[i] * scale * scale);
    EXPECT_DOUBLE_EQ(msg.orientation_covariance[0], -1.0);
}

TEST(ImuConversion, PreservesUnavailableAccelerationCovarianceAndValidOrientation)
{
    sensor_msgs::msg::Imu msg;
    msg.linear_acceleration_covariance.fill(0.4);
    msg.linear_acceleration_covariance[0] = -1.0;
    msg.orientation.w = 1.0;
    msg.orientation_covariance.fill(0.02);
    const auto before = msg;
    point_lio_enhance::convertImuToSi(msg, 9.7947);
    EXPECT_EQ(msg.linear_acceleration_covariance, before.linear_acceleration_covariance);
    EXPECT_EQ(msg.orientation, before.orientation);
    EXPECT_EQ(msg.orientation_covariance, before.orientation_covariance);
}
