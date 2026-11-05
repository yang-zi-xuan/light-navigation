#pragma once

#include <Eigen/Geometry>
#include <stdexcept>

namespace g1_navigation
{
// Odometry twist 属于 child frame。先完整旋转，再取水平线速度和世界 z 角速度。
inline Eigen::Vector3d planarVelocityInWorld(const Eigen::Quaterniond &orientation,
                                            const Eigen::Vector3d &linear_body,
                                            const Eigen::Vector3d &angular_body)
{
    if (!orientation.coeffs().allFinite() || orientation.norm() < 1e-6 ||
        !linear_body.allFinite() || !angular_body.allFinite())
    {
        throw std::invalid_argument("Non-finite twist or invalid orientation quaternion");
    }
    const Eigen::Quaterniond normalized = orientation.normalized();
    const Eigen::Vector3d linear_world = normalized * linear_body;
    const Eigen::Vector3d angular_world = normalized * angular_body;
    return {linear_world.x(), linear_world.y(), angular_world.z()};
}

// 将当前机体坐标系的平面速度转换到 map 系，body_yaw 为当前机体在 map 中的航向。
inline Eigen::Vector3d bodyVelocityInWorld(const Eigen::Vector3d &body_velocity,
                                           double body_yaw)
{
    const double c = std::cos(body_yaw);
    const double s = std::sin(body_yaw);
    return {c * body_velocity.x() - s * body_velocity.y(),
            s * body_velocity.x() + c * body_velocity.y(), body_velocity.z()};
}

inline Eigen::Vector3d referenceVelocityInWorld(const Eigen::Vector3d &velocity, double yaw)
{
    return bodyVelocityInWorld(velocity, yaw);
}
}  // namespace g1_navigation
