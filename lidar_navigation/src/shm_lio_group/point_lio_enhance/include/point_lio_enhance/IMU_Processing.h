// IMU_Processing.h: IMU 静态初始化。
// ImuProcess 在系统启动阶段累积静止时的 IMU 读数，得到平均加速度与平均角速度，
// 供 laserMapping.cpp 估计初始重力方向、姿态和零偏。本版本不做 IMU 前向传播与点云去畸变，
// 去畸变由逐批点的状态更新和 pointBodyToWorld_TimeTransform 完成。
#pragma once
#include <cmath>
#include <math.h>
#include <csignal>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Eigen>
#include "common_lib.h"
#include "point_lio_enhance/stationary_imu.h"
#include <chrono>
#include <pcl/common/io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/kdtree/kdtree_flann.h>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

/// *************Preconfiguration

// 静态初始化的最少 IMU 样本数，同时还需满足 stationary_duration_s 连续静止时长。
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
    // 处理一个数据组。初始化未完成时用 meas.imu 累积均值，达到最少样本数和连续静止时长后
    // 结束初始化；pcl_un_ 在初始化结束的那次调用以及此后每次调用中被设置为 meas.lidar。
    void Process(const MeasureGroup &meas, PointCloudXYZI::Ptr &pcl_un_);
    // 设置 cov_gyr_scale 与 cov_vel_scale，当前源码没有调用方。
    void set_gyr_cov(const V3D &scaler);
    void set_acc_cov(const V3D &scaler);
    // 由静止比力方向和 gravity_ 计算 IMU 到 map 的初始姿态，yaw 单位为弧度。
    // 先在重力水平参考中施加 yaw，再旋转到配置的 map 重力方向。
    void Set_init(const Eigen::Vector3d &tmp_gravity, Eigen::Matrix3d &rot, double initial_yaw_rad);
    // Static specific force cannot independently calibrate transverse bias and tilt.
    // Add their correlated prior in IMU error coordinates, preserving the base P.
    void AddInitialBiasUncertainty(Eigen::Matrix<double, 30, 30> &covariance,
                                    const Eigen::Matrix3d &rotation) const;
    // 检查初始化窗口的加速度和角速度，出现运动或无效样本时重新积累。
    bool stationary(const MeasureGroup &meas) const;
    // Statistics use the same input units as mean_acc. Quiet IMU alone cannot
    // authorize a runtime zero-velocity update; the caller enables the G1 gait prior.
    g1_lio::StationaryImuSummary stationarySummary() const;
    g1_lio::StationaryImuSummary stationarySummary(double end_stamp) const;
    double expected_acc_norm = 9.7947;
    double stationary_duration_s = 1.0;
    double stationary_gyro_rad_s = 0.08;
    double stationary_accel_ratio = 0.04;
    double initial_accel_bias_std_m_s2 = 0.1; // Unknown per-axis bias prior, m/s^2; not a calibration.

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

    int init_iter_num = 0;
    double first_static_stamp_ = -1.0;
    double last_static_stamp_ = -1.0;
    g1_lio::StationaryImuWindow stationary_window_;
    std::chrono::steady_clock::time_point last_init_warning_{};
    rclcpp::Logger logger;
};
