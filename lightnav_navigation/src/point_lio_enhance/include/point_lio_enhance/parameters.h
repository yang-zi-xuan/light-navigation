// #ifndef PARAM_H
// #define PARAM_H
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Eigen>
#include <Eigen/Core>
#include <cstring>
#include "point_lio_enhance/preprocess.h"
#include "point_lio_enhance/IMU_Processing.h"
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <mutex>
#include <omp.h>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <unistd.h>
#include <utils/OctVoxMap/OctVoxMap.hpp>
#include <condition_variable>
#include <sensor_msgs/msg/imu.hpp>
#include <pcl/common/transforms.h>
#include <geometry_msgs/msg/vector3.hpp>

using OctVoxMapType = LI2Sup::OctVoxMap<Eigen::Vector3f, float>;

extern bool is_first_frame;
extern double lidar_end_time, first_lidar_time, time_con;
extern double last_timestamp_lidar, last_timestamp_imu, last_timestamp_vel;
extern int tbb_max_thread_global;
extern OctVoxMapType::Options octVoxMap_options_;
extern int ivox_nearby_type;
extern state_output state_out;
extern std::string lid_topic, imu_topic, vel_topic;
extern std::string odom_topic;
extern std::string world_frame;
extern std::string imu_frame, lidar_frame, reference_frame;

extern bool prop_at_freq_of_imu, check_satu, con_frame, cut_frame;
extern double down_curve_rate_threshold;
extern bool use_imu_as_input, space_down_sample;
extern bool extrinsic_est_en;
extern int init_map_size, con_frame_num;
extern double match_s, satu_acc, satu_gyro, time_compress_ms;
extern float plane_thr;
extern double filter_size_surf_min, filter_size_map_min, fov_deg;
// extern double cube_len;
extern float DET_RANGE;
extern bool imu_en, vel_en;
extern double laser_point_cov, acc_norm;
extern double laser_point_sigma_angle, laser_point_sigma_dist;
extern double acc_cov_input, gyr_cov_input, vel_cov;
extern double gyr_cov_output, acc_cov_output, jerk_cov_output, b_gyr_cov, b_acc_cov, gravity_cov;
extern double imu_meas_acc_cov, imu_meas_omg_cov;
extern double vel_meas_cov;
extern std::string vel_msg_type;
extern bool vel_in_imu_frame, vel_zero_z;
extern double vel_meas_cov_z, vel_max_input_var, vel_max_speed, vel_chi2_gate;
extern int lidar_type;
extern std::vector<double> gravity;

extern bool extrinsic_log_en;
extern shared_ptr<Preprocess> p_pre;
extern shared_ptr<ImuProcess> p_imu;
extern bool is_first_frame;

// A_wrt_B means pose of frame A expressed in frame B:
//   p_B = R_A_wrt_B * p_A + T_A_wrt_B
// pl 为唯一的雷达（primary lidar），base_link 为与雷达、IMU 刚性连接的车体坐标系。
extern std::vector<double> extrinT_pl_wrt_base_link;
extern std::vector<double> extrinR_pl_wrt_base_link;
extern std::vector<double> extrinT_pl_wrt_imu;
extern std::vector<double> extrinR_pl_wrt_imu;
extern double time_diff_lidar_to_imu;
extern double imu_wait_timeout_s;
extern double first_imu_time;
extern int cut_frame_num, orig_odom_freq;
extern double online_refine_time; //unit: s
extern bool cut_frame_init;
extern double time_update_last, time_current, time_predict_last_const, t_last;

extern std::vector<double> initial_base_link_T;
// 运动启动（ImuProcess::movingStart）时的初始标准差，仅 initializeG1Pose 使用。
extern double init_moving_velocity_std_m_s;
extern double init_moving_attitude_std_rad;
extern double init_moving_gyro_bias_std_rad_s;
extern double init_moving_accel_bias_std_m_s2;

extern MeasureGroup Measures;

void readParameters(shared_ptr<rclcpp::Node> &nh);
Eigen::Matrix<double, 3, 1> SO3ToEuler(const SO3 &orient);
void reset_cov(Eigen::Matrix<double, 24, 24> &P_init);
void reset_cov_output(Eigen::Matrix<double, 30, 30> &P_init_output);
