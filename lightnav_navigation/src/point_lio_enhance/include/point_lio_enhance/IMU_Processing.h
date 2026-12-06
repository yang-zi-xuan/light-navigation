// IMU_Processing.h: IMU 静态初始化。
// ImuProcess 在系统启动阶段累积一段时间内的 IMU 读数，得到平均加速度与平均角速度，
// 供 laserMapping.cpp 估计初始重力方向、姿态和零偏。本版本不做 IMU 前向传播与点云去畸变，
// 去畸变由逐批点的状态更新和 pointBodyToWorld_TimeTransform 完成。
#pragma once
#include <cmath>
#include <math.h>
#include <csignal>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Eigen>
#include "common_lib.h"
#include <pcl/common/io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/kdtree/kdtree_flann.h>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

/// *************Preconfiguration

// 初始化窗口的最少 IMU 样本数，同时还需满足 stationary_duration_s 连续时长。
#define MAX_INI_COUNT (100)
// 按 curvature(点相对帧起始时刻的偏移，单位 ms)比较两点，用于点云排序和集合差。
const bool time_list(PointType &x, PointType &y); // {return (x.curvature < y.curvature);};

/// *************IMU Process and undistortion
// IMU 静态初始化器。Process 在 imu_need_init_ 为 true 时累积 IMU 读数，
// 累积结束后原样返回激光点云，不修改点坐标。
class ImuProcess
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    ImuProcess();
    ~ImuProcess();

    // 清空均值与计数，重新进入初始化状态。首次累积和 flg_reset 复位流程会调用。
    void Reset();
    // 处理一个数据组。初始化未完成时用 meas.imu 累积均值，窗口达到最少样本数和最短时长后
    // 按平均角速度与平均比力模长判断一次：通过则结束初始化，不通过则丢弃窗口重新累积。
    // pcl_un_ 在初始化结束的那次调用以及此后每次调用中被设置为 meas.lidar。
    void Process(const MeasureGroup &meas, PointCloudXYZI::Ptr &pcl_un_);
    // 设置 cov_gyr_scale 与 cov_vel_scale，当前源码没有调用方。
    void set_gyr_cov(const V3D &scaler);
    void set_acc_cov(const V3D &scaler);
    // 由静止比力方向和 gravity_ 计算 IMU 到 map 的初始姿态，yaw 单位为弧度。
    // 先在重力水平参考中施加 yaw，再旋转到配置的 map 重力方向。
    void Set_init(const Eigen::Vector3d &tmp_gravity, Eigen::Matrix3d &rot, double initial_yaw_rad);
    // 最近一次未能完成初始化的原因，仅用于日志和测试，不参与接受判断。
    const char *initializationWaitReason() const { return init_wait_reason_; }
    double expected_acc_norm = 9.7947;  // 静止比力模长，m/s^2，由 mapping.acc_norm 赋值
    double stationary_duration_s = 0.5;  // 窗口最短连续时长，s；与 MAX_INI_COUNT 同时满足
    double stationary_gyro_rad_s = 1.5;  // 窗口平均角速度向量模长上限，rad/s，只用于排除明显异常数据
    double stationary_accel_ratio = 0.5;  // 窗口平均比力模长偏离 expected_acc_norm 的比例上限，只用于排除明显异常数据
    double moving_gyro_rad_s = 0.04;  // 窗口平均角速度模长超过该值视为运动启动，rad/s；静止窗口实测约 0.01
    double moving_accel_dev_m_s2 = 0.3;  // 窗口平均比力模长偏离 expected_acc_norm 超过该值视为运动启动，m/s^2；静止窗口实测小于 0.05

    // 初始化窗口平均值是否显示机器人在转动或加速。此时平均角速度不是陀螺零偏，
    // 平均比力模长偏差不是加速度计零偏，initializeG1Pose 不采信它们作为零偏初值。
    // 仅在 imu_need_init_ 为 false 之后有意义。
    bool movingStart() const
    {
        return mean_gyr.norm() > moving_gyro_rad_s ||
               std::abs(mean_acc.norm() - expected_acc_norm) > moving_accel_dev_m_s2;
    }

    MD(12, 12) state_cov = MD(12, 12)::Identity();  // 当前源码没有使用
    int lidar_type;  // 由 main 赋值为 preprocess.lidar_type，当前没有读取
    V3D gravity_;  // map 中的重力向量，单位 m/s^2，由已校验的 mapping.gravity 赋值
    bool imu_en;  // 由 main 赋值为 mapping.imu_en，当前没有读取
    V3D mean_acc;  // 静止期间加速度读数均值，单位同 IMU 输出，见 mapping.acc_norm
    V3D mean_gyr;  // 静止期间角速度读数均值，rad/s，作为陀螺零偏初值
    bool imu_need_init_ = true;  // true 表示仍在累积静止读数
    bool after_imu_init_ = false;  // 初始化完成的当次 Process 调用中置 true，Reset 时清零
    bool b_first_frame_ = true;  // true 表示尚未收到第一帧初始化数据
    double time_last_scan = 0.0;  // 当前源码只在 Reset 中清零
    V3D cov_gyr_scale = V3D(0.0001, 0.0001, 0.0001);  // 仅由 set_gyr_cov 修改，当前没有读取
    V3D cov_vel_scale = V3D(0.0001, 0.0001, 0.0001);  // 仅由 set_acc_cov 修改，当前没有读取

  private:
    // 用 meas.imu 的读数更新均值，N 为已累积样本数，随处理的样本递增。
    void IMU_init(const MeasureGroup &meas, int &N);

    // 对已满的窗口平均值做一次判断，返回拒绝原因，通过时返回 nullptr。
    const char *windowRejection() const;
    const char *init_wait_reason_ = "waiting_for_samples";
    rclcpp::Clock init_status_clock_{RCL_STEADY_TIME};
    int init_iter_num = 0;
    double first_static_stamp_ = -1.0;
    double last_static_stamp_ = -1.0;
    rclcpp::Logger logger;
};
