// li_initialization.h: 传感器输入的订阅回调与数据同步接口。
// livox_pcl_cbk、imu_cbk、vel_cbk 把激光、IMU、轮速计数据整理后放入全局队列，
// sync_packages 把最新点云和连续惯性样本组装为 MeasureGroup，交给 LIO 主循环。
// 全局队列和待交接组只在 executor 中读写，LIO 线程独占已经交接的数据组。
#pragma once

#include <chrono>
#include "common_lib.h"
#include "point_lio_enhance/Estimator.h"
// 单帧点数上限常量，沿用上游，当前源码没有引用。
#define MAXN (720000)

// 在线标定与时间同步相关全局变量，沿用 Point-LIO。除下面三个时间偏移外，
// 当前源码没有引用这些变量，定义见 li_initialization.cpp。
extern bool data_accum_finished, data_accum_start, online_calib_finish, refine_print;
extern int frame_num_init;
extern double time_lag_IMU_wtr_lidar, move_start_time,
    online_calib_starts_time;

// IMU 相对激光、轮速计的时间偏移，单位 s，初值为 0 且没有赋值语句，仅被回调作为减数使用。
// 可配置的时间偏移是参数 common.time_diff_lidar_to_imu。
extern double timediff_imu_to_lidar, timediff_imu_to_vel;
extern bool timediff_set_flg;
extern V3D gravity_lio;
// extern int scan_count;
extern int frame_ct, wait_num;
// 输入缓存。lidar_buffer 只保留预处理后终点最晚的激光帧，time_buffer 保存其起始时刻(s)，
// imu_deque、vel_deque 保存已校正时间戳的 IMU 与轮速计消息，均按时间升序排列。
// 原始队列及待交接样本各按 4096 条保护，容量不足时 FATAL 并关闭 ROS，不静默截断。
extern std::deque<PointCloudXYZI::Ptr> lidar_buffer;
extern std::deque<double> time_buffer;
extern std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_deque;
extern std::deque<geometry_msgs::msg::TwistStamped::ConstSharedPtr> vel_deque;
extern std::deque<V3D> vel_var_deque;
extern std::mutex m_time;
extern bool lidar_pushed, imu_pushed;
extern double imu_first_time;

// G1 PointCloud2 点云回调。预处理后用终点更晚的点云替换 lidar_buffer 与 time_buffer 输入槽。
// 时间戳回退时清空缓存并丢弃该帧。
void livox_pcl_cbk(sensor_msgs::msg::PointCloud2::SharedPtr msg);
// IMU 回调。按 common.time_diff_lidar_to_imu 校正时间戳后放入 imu_deque，
// 时间戳回退时清空 imu_deque 并丢弃该条消息。
void imu_cbk(sensor_msgs::msg::Imu::ConstSharedPtr msg_in);
// 轮速计回调，仅在 mapping.vel_en 为 true 时订阅。校正时间戳后放入 vel_deque，回退处理同 imu_cbk。
void vel_cbk(geometry_msgs::msg::TwistStamped::ConstSharedPtr msg_in);
// 机身/轮速 Odometry 回调：校验协方差门限与速度包络，满队丢弃最旧样本且永不关闭主定位。
void odom_vel_cbk(nav_msgs::msg::Odometry::ConstSharedPtr msg_in);
// 使用终点更晚的点云替换 meas 中尚未交接的帧，保留并继续聚合全部 IMU/轮速样本。
// 返回 true 表示 IMU 已覆盖点云终点，可以尝试交接；返回 false 时继续等待覆盖或新帧。
// 持续未覆盖期间换帧不刷新等待期限，超时只丢点云，已聚合的惯性样本保留到下一帧。
bool sync_packages(MeasureGroup &meas,
                   std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now());

enum class MeasurementHandoff { Waiting, Ready, Overflow };

// 调用者持有交接锁。未消费的点云槽不能覆盖，旧帧尾部惯性样本先于新组保留。
// 总缓存超过上限时不修改任一组，由调用者停止定位并报告输入连续性丢失。
MeasurementHandoff handoffMeasurements(MeasureGroup &pending, MeasureGroup &consumer);

// 消费点云后保留尚未预测到的 IMU/速度尾部，下一次交接在其后追加样本。
// 初始化已用于均值统计的样本应继续使用 MeasureGroup::clear 完整清空。
void finishMeasurementGroup(MeasureGroup &meas);

// #endif
