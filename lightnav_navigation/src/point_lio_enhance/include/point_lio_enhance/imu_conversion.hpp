#pragma once

#include <sensor_msgs/msg/imu.hpp>

namespace point_lio_enhance
{

// scale 为已通过参数校验的有限正数。只把加速度从 g 转成 m/s²，角速度保持 rad/s。
inline void convertImuToSi(sensor_msgs::msg::Imu &msg, double scale)
{
    msg.linear_acceleration.x *= scale;
    msg.linear_acceleration.y *= scale;
    msg.linear_acceleration.z *= scale;
    if (msg.linear_acceleration_covariance[0] >= 0.0)
    {
        const double variance_scale = scale * scale;
        for (double &value : msg.linear_acceleration_covariance)
            value *= variance_scale;
    }

    const auto &q = msg.orientation;
    if (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w < 1e-12)
        msg.orientation_covariance[0] = -1.0;
}

}  // namespace point_lio_enhance
