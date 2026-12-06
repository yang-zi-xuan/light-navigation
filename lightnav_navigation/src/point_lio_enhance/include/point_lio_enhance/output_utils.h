#pragma once

#include <Eigen/Eigen>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/point_types.h>

#include "common_lib.h"

/**
 * @brief 从 TransformStamped 中提取 child_wrt_parent 变换
 * @param tf_msg lookupTransform 返回的 TransformStamped
 * @return std::pair<M3D, V3D> first = R_child_wrt_parent, second = T_child_wrt_parent
 *
 * ROS2 tf 的语义与本项目统一为:
 *   p_parent = R_child_wrt_parent * p_child + T_child_wrt_parent
 */
inline std::pair<M3D, V3D> extract_transform(const geometry_msgs::msg::TransformStamped &tf_msg)
{
    V3D t(tf_msg.transform.translation.x, tf_msg.transform.translation.y,
          tf_msg.transform.translation.z);

    Q4D q(tf_msg.transform.rotation.w, tf_msg.transform.rotation.x, tf_msg.transform.rotation.y,
          tf_msg.transform.rotation.z);
    if (q.norm() == 0.0)
    {
        q = Q4D::Identity();
    }
    else
    {
        q.normalize();
    }

    return {q.toRotationMatrix(), t};
}

/**
 * @brief 已知 A_wrt_world 和 B_wrt_A，计算 B_wrt_world
 * @param odom_A_wrt_world 内部状态载体，pose 在 world，linear 在 world，angular 在 A
 * @param R_B_wrt_A  B_wrt_A 的旋转
 * @param T_B_wrt_A  B_wrt_A 的平移
 * @return B 原点的标准 Odometry，pose 在 world，linear 与 angular 均在 B
 *
 * 统一语义:
 *   p_world = R_A_wrt_world * p_A + T_A_wrt_world
 *   p_A     = R_B_wrt_A     * p_B + T_B_wrt_A
 */
inline nav_msgs::msg::Odometry
transform_odom_to_new_frame(const nav_msgs::msg::Odometry &odom_A_wrt_world, const M3D &R_B_wrt_A,
                            const V3D &T_B_wrt_A)
{
    V3D T_A_wrt_world(odom_A_wrt_world.pose.pose.position.x, odom_A_wrt_world.pose.pose.position.y,
                      odom_A_wrt_world.pose.pose.position.z);

    Q4D q_A_wrt_world(
        odom_A_wrt_world.pose.pose.orientation.w, odom_A_wrt_world.pose.pose.orientation.x,
        odom_A_wrt_world.pose.pose.orientation.y, odom_A_wrt_world.pose.pose.orientation.z);
    if (q_A_wrt_world.norm() == 0.0)
    {
        q_A_wrt_world = Q4D::Identity();
    }
    else
    {
        q_A_wrt_world.normalize();
    }

    M3D R_A_wrt_world = q_A_wrt_world.toRotationMatrix();

    M3D R_B_wrt_world = R_A_wrt_world * R_B_wrt_A;
    V3D T_B_wrt_world = T_A_wrt_world + R_A_wrt_world * T_B_wrt_A;

    Q4D q_B_wrt_world(R_B_wrt_world);
    q_B_wrt_world.normalize();

    V3D vel_A_in_W(odom_A_wrt_world.twist.twist.linear.x, odom_A_wrt_world.twist.twist.linear.y,
                   odom_A_wrt_world.twist.twist.linear.z);

    V3D ang_A_in_A(odom_A_wrt_world.twist.twist.angular.x, odom_A_wrt_world.twist.twist.angular.y,
                   odom_A_wrt_world.twist.twist.angular.z);

    // 滤波器角速度属于 IMU/A 轴，先旋转到 world 后与 world 杆臂做叉乘。
    V3D ang_A_in_W = R_A_wrt_world * ang_A_in_A;
    V3D offset_A_to_B_in_W = T_B_wrt_world - T_A_wrt_world;
    V3D vel_B_in_W = vel_A_in_W + ang_A_in_W.cross(offset_A_to_B_in_W);
    // ROS Odometry 的 twist 统一表达在 child B。静态外参平移不改变角速度。
    V3D vel_B_in_B = R_B_wrt_world.transpose() * vel_B_in_W;
    V3D ang_B_in_B = R_B_wrt_A.transpose() * ang_A_in_A;

    nav_msgs::msg::Odometry new_odom = odom_A_wrt_world;

    new_odom.pose.pose.position.x = T_B_wrt_world.x();
    new_odom.pose.pose.position.y = T_B_wrt_world.y();
    new_odom.pose.pose.position.z = T_B_wrt_world.z();

    new_odom.pose.pose.orientation.w = q_B_wrt_world.w();
    new_odom.pose.pose.orientation.x = q_B_wrt_world.x();
    new_odom.pose.pose.orientation.y = q_B_wrt_world.y();
    new_odom.pose.pose.orientation.z = q_B_wrt_world.z();

    new_odom.twist.twist.linear.x = vel_B_in_B.x();
    new_odom.twist.twist.linear.y = vel_B_in_B.y();
    new_odom.twist.twist.linear.z = vel_B_in_B.z();

    new_odom.twist.twist.angular.x = ang_B_in_B.x();
    new_odom.twist.twist.angular.y = ang_B_in_B.y();
    new_odom.twist.twist.angular.z = ang_B_in_B.z();

    return new_odom;
}

// 将标准 child twist 的参考点里程计表达为同位置、坐标轴始终平行 world 的虚拟参考系。
// 固定朝向的角速度为零；线速度仍是该参考点的完整三维速度。
// 两组三轴方差是 world 基底下的固定先验，单位分别为 m² 和 m²/s²。
inline nav_msgs::msg::Odometry
makeGravityAlignedOdometry(const nav_msgs::msg::Odometry &reference_odom,
                           const std::string &gravity_frame, const V3D &position_variance,
                           const V3D &linear_velocity_variance)
{
    Q4D orientation(reference_odom.pose.pose.orientation.w, reference_odom.pose.pose.orientation.x,
                     reference_odom.pose.pose.orientation.y, reference_odom.pose.pose.orientation.z);
    orientation.normalize();
    const M3D world_from_reference = orientation.toRotationMatrix();
    const auto &velocity = reference_odom.twist.twist.linear;
    const V3D world_velocity = world_from_reference * V3D(velocity.x, velocity.y, velocity.z);

    nav_msgs::msg::Odometry result;
    result.header = reference_odom.header;
    result.child_frame_id = gravity_frame;
    result.pose.pose.position = reference_odom.pose.pose.position;
    result.pose.pose.orientation.w = 1.0;
    result.twist.twist.linear.x = world_velocity.x();
    result.twist.twist.linear.y = world_velocity.y();
    result.twist.twist.linear.z = world_velocity.z();

    // 固定先验直接填 world XYZ 对角项，不随实际雷达姿态旋转；其余项保持默认零。
    for (int axis = 0; axis < 3; ++axis)
    {
        result.pose.covariance[axis * 6 + axis] = position_variance(axis);
        result.twist.covariance[axis * 6 + axis] = linear_velocity_variance(axis);
    }
    return result;
}

/**
 * @brief 将 PointCloudXYZI (PointXYZINormal) 拷贝追加到 PointXYZI 点云
 * @param src 源点云
 * @param dst 目标点云（追加到末尾）
 */
inline void copyPointCloudToPCL(const PointCloudXYZI::Ptr &src,
                                pcl::PointCloud<pcl::PointXYZI>::Ptr &dst)
{
    if (!src || src->empty())
    {
        return;
    }

    if (!dst)
    {
        dst = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
    }

    size_t target_size = dst->points.size();
    dst->points.resize(target_size + src->points.size());

    for (size_t i = 0; i < src->points.size(); ++i)
    {
        dst->points[target_size + i].x = src->points[i].x;
        dst->points[target_size + i].y = src->points[i].y;
        dst->points[target_size + i].z = src->points[i].z;
        dst->points[target_size + i].intensity = src->points[i].intensity;
    }
}
