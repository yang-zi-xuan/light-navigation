#include "point_lio_enhance/parameters.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

bool is_first_frame = true;
double lidar_end_time = 0.0, first_lidar_time = 0.0, time_con = 0.0;
double last_timestamp_lidar = -1.0, last_timestamp_imu = -1.0, last_timestamp_vel = -1.0;
int pcd_index = 0;
OctVoxMapType::Options octVoxMap_options_;
int ivox_nearby_type = 6;

int tbb_max_thread_global = 1;

std::vector<double> extrinT_pl_wrt_base_link(3, 0.0);
std::vector<double> extrinR_pl_wrt_base_link(9, 0.0);
std::vector<double> extrinT_pl_wrt_imu(3, 0.0);
std::vector<double> extrinR_pl_wrt_imu(9, 0.0);
state_output state_out;
std::string world_frame;
std::string imu_frame, lidar_frame, reference_frame, gravity_reference_frame;

std::string lid_topic, imu_topic, vel_topic;
std::string odom_topic, odom_imu_topic, odom_lidar_topic, odom_gravity_aligned_topic;
std::string primary_pcl_topic;
std::string ros_output_log_file_path = std::string(ROOT_DIR) + "Log";
std::string map_file_path;
bool prop_at_freq_of_imu = true, check_satu = true, con_frame = false, cut_frame = false;
double down_curve_rate_threshold = 0.0;
bool use_imu_as_input = false, space_down_sample = true,
     publish_odometry_without_downsample = false;
int init_map_size = 10, con_frame_num = 1;
double match_s = 81, satu_acc, satu_gyro;
float plane_thr = 0.1f;
double filter_size_surf_min = 0.5, filter_size_map_min = 0.5, fov_deg = 180;
// double cube_len = 2000;
float DET_RANGE = 450;
bool imu_en = true;
bool vel_en = true;
double laser_point_cov = 0.01, acc_norm;
double laser_point_sigma_angle, laser_point_sigma_dist;

double vel_cov, acc_cov_input, gyr_cov_input;
double gyr_cov_output, acc_cov_output, jerk_cov_output, b_gyr_cov, b_acc_cov, gravity_cov;
double imu_meas_acc_cov, imu_meas_omg_cov;
double vel_meas_cov, chassis_angvel_meas_cov;
int lidar_type, pcd_save_interval;
std::vector<double> gravity;
bool runtime_pos_log, pcd_save_en, pcd_auto_save, path_en, accumulate_publish_en,
    extrinsic_est_en = true;
bool scan_pub_en, extrinsic_log_en = false, ros_output_log_enable = true;
shared_ptr<Preprocess> p_pre;
shared_ptr<ImuProcess> p_imu;
double time_update_last = 0.0, time_current = 0.0, time_predict_last_const = 0.0, t_last = 0.0;
double time_diff_lidar_to_imu = 0.0;
double imu_wait_timeout_s = 2.0;

double first_imu_time = 0.0;
int cut_frame_num = 1, orig_odom_freq = 10;
double online_refine_time = 20.0; // unit: s
bool cut_frame_init = true;

bool use_pre_build_map = false;
std::string pre_build_map_path = "";
std::vector<double> pre_build_map_T(3, 0.0);
std::vector<double> initial_base_link_T;
double pre_build_map_yaw = 0.0;
int frames_skip_before_mapping = 0;
double init_moving_velocity_std_m_s = 1.0;
double init_moving_attitude_std_rad = 0.03;
double init_moving_gyro_bias_std_rad_s = 0.05;
double init_moving_accel_bias_std_m_s2 = 0.1;

MeasureGroup Measures;

ofstream fout_out, fout_imu_pbp, fout_rtk;

// 创建预处理与 IMU 初始化对象，声明并读取节点参数，最后传入配置的重力向量。
void readParameters(shared_ptr<rclcpp::Node> &nh)
{
    p_pre.reset(new Preprocess());
    p_imu.reset(new ImuProcess());

    imu_frame = nh->declare_parameter<std::string>("common.imu_frame", "g1_lio_imu");
    lidar_frame = nh->declare_parameter<std::string>("common.lidar_frame", "livox_frame");
    reference_frame = nh->declare_parameter<std::string>("common.reference_frame", "g1_lidar_base");
    gravity_reference_frame =
        nh->declare_parameter<std::string>("common.gravity_reference_frame", "g1_world_base");
    p_pre->max_scan_ms = nh->declare_parameter<double>("preprocess.max_scan_ms", 200.0);
    p_imu->stationary_duration_s = nh->declare_parameter<double>("init.stationary_duration_s", 0.5);
    p_imu->stationary_gyro_rad_s = nh->declare_parameter<double>("init.stationary_gyro_rad_s", 1.5);
    p_imu->stationary_accel_ratio = nh->declare_parameter<double>("init.stationary_accel_ratio", 0.5);
    p_imu->moving_gyro_rad_s = nh->declare_parameter<double>("init.moving_gyro_rad_s", 0.04);
    p_imu->moving_accel_dev_m_s2 = nh->declare_parameter<double>("init.moving_accel_dev_m_s2", 0.3);
    init_moving_velocity_std_m_s = nh->declare_parameter<double>("init.moving_velocity_std_m_s", 1.0);
    init_moving_attitude_std_rad = nh->declare_parameter<double>("init.moving_attitude_std_rad", 0.03);
    init_moving_gyro_bias_std_rad_s = nh->declare_parameter<double>("init.moving_gyro_bias_std_rad_s", 0.05);
    init_moving_accel_bias_std_m_s2 = nh->declare_parameter<double>("init.moving_accel_bias_std_m_s2", 0.1);

    nh->declare_parameter<int>("system.tbb_max_thread_global", 1);
    nh->declare_parameter<double>("system.imu_wait_timeout_s", 2.0);
    nh->declare_parameter<bool>("prop_at_freq_of_imu", true);
    nh->declare_parameter<bool>("use_imu_as_input", true);
    nh->declare_parameter<bool>("check_satu", true);
    nh->declare_parameter<int>("init_map_size", 100);
    nh->declare_parameter<bool>("space_down_sample", true);
    nh->declare_parameter<double>("mapping.satu_acc", 3.0);
    nh->declare_parameter<double>("mapping.satu_gyro", 35.0);
    nh->declare_parameter<double>("mapping.acc_norm", 9.7947);
    nh->declare_parameter<float>("mapping.plane_thr", 0.05f);
    nh->declare_parameter<int>("point_filter_num", 2);
    nh->declare_parameter<double>("down_curve_rate_threshold", 0.0);
    nh->declare_parameter<std::string>("common.lid_topic", "/livox/lidar");
    nh->declare_parameter<std::string>("common.imu_topic", "/livox/imu");
    nh->declare_parameter<std::string>("common.vel_topic", "/livox/vel");
    nh->declare_parameter<std::string>("common.world_frame", "odom");
    nh->declare_parameter<std::string>("ros_output.odom_topic",
                                       "/odometry_base_link_to_world_frame");
    nh->declare_parameter<std::string>("ros_output.odom_imu_topic", "/Odometry");
    nh->declare_parameter<std::string>("ros_output.odom_lidar_topic",
                                       "/odometry_lidar_to_world_frame");
    nh->declare_parameter<std::string>("ros_output.gravity_aligned_odom_topic",
                                       "/g1/odometry/gravity_aligned");
    nh->declare_parameter<std::string>("ros_output.primary_pcl_topic", "/cloud_registered");
    nh->declare_parameter<bool>("ros_output.log_enable", true);
    nh->declare_parameter<std::string>("ros_output.log_file_path", std::string(ROOT_DIR) + "Log");
    nh->declare_parameter<std::string>("pcd_save.map_file_path", "./map.pcd");
    nh->declare_parameter<bool>("common.con_frame", false);
    nh->declare_parameter<int>("common.con_frame_num", 1);
    nh->declare_parameter<bool>("common.cut_frame", false);
    nh->declare_parameter<double>("common.time_diff_lidar_to_imu", 0.0);
    nh->declare_parameter<double>("filter_size_surf", 0.5);
    nh->declare_parameter<double>("filter_size_map", 0.5);
    // nh.param<double>("cube_side_length",cube_len,2000);
    nh->declare_parameter<float>("mapping.det_range", 300.f);
    nh->declare_parameter<double>("mapping.fov_degree", 180);
    nh->declare_parameter<bool>("mapping.imu_en", true);
    nh->declare_parameter<bool>("mapping.vel_en", true);
    nh->declare_parameter<bool>("mapping.extrinsic_est_en", true);
    nh->declare_parameter<double>("mapping.lidar_meas_cov", 0.1);
    nh->declare_parameter<double>("mapping.lidar_sigma_angle", 0.001);
    nh->declare_parameter<double>("mapping.lidar_sigma_dist", 0.05);
    nh->declare_parameter<double>("mapping.acc_cov_input", 0.1);
    nh->declare_parameter<double>("mapping.vel_cov", 20);
    nh->declare_parameter<double>("mapping.gyr_cov_input", 0.1);
    nh->declare_parameter<double>("mapping.gyr_cov_output", 0.1);
    nh->declare_parameter<double>("mapping.acc_cov_output", 0.1);
    nh->declare_parameter<double>("mapping.jerk_cov_output", 0.1);
    nh->declare_parameter<double>("mapping.b_gyr_cov", 0.0001);
    nh->declare_parameter<double>("mapping.b_acc_cov", 0.0001);
    nh->declare_parameter<double>("mapping.gravity_cov", 0.00001);
    nh->declare_parameter<double>("mapping.imu_meas_acc_cov", 0.1);
    nh->declare_parameter<double>("mapping.imu_meas_omg_cov", 0.1);
    // double vel_meas_cov, chassis_angvel_meas_cov;
    nh->declare_parameter<double>("mapping.vel_meas_cov", 0.1);
    nh->declare_parameter<double>("mapping.chassis_angvel_meas_cov", 0.4);

    nh->declare_parameter<double>("preprocess.blind", 1.0);
    nh->declare_parameter<int>("preprocess.lidar_type", 1);
    nh->declare_parameter<int>("preprocess.scan_line", 16);
    nh->declare_parameter<int>("preprocess.scan_rate", 10);
    nh->declare_parameter<int>("preprocess.timestamp_unit", 1);
    nh->declare_parameter<double>("mapping.match_s", 81);
    nh->declare_parameter<std::vector<double>>("mapping.gravity", {0, 0, -9.7947});
    nh->declare_parameter<std::vector<double>>("mapping.extrinsic_T_pl_wrt_base_link", {0, 0, 0});
    nh->declare_parameter<std::vector<double>>("mapping.extrinsic_R_pl_wrt_base_link",
                                               {1, 0, 0, 0, 1, 0, 0, 0, 1});
    nh->declare_parameter<std::vector<double>>("mapping.extrinsic_T_pl_wrt_imu", {0, 0, 0});
    nh->declare_parameter<std::vector<double>>("mapping.extrinsic_R_pl_wrt_imu",
                                               {1, 0, 0, 0, 1, 0, 0, 0, 1});
    nh->declare_parameter<bool>("odometry.publish_odometry_without_downsample", false);
    nh->declare_parameter<bool>("publish.path_en", true);
    nh->declare_parameter<bool>("publish.scan_publish_en", true);
    nh->declare_parameter<bool>("publish.accumulate_publish_en", false);
    nh->declare_parameter<bool>("publish.extrinsic_log_enable", false);
    nh->declare_parameter<bool>("runtime_pos_log_enable", false);
    nh->declare_parameter<bool>("pcd_save.pcd_save_en", false);
    nh->declare_parameter<bool>("pcd_save.pcd_auto_save", false);
    nh->declare_parameter<int>("pcd_save.interval", -1);
    nh->declare_parameter<float>("ivox_resolution", 0.2);
    nh->declare_parameter<int>("ivox_nearby_type", 18);

    nh->declare_parameter<bool>("init.use_pre_build_map", false);
    nh->declare_parameter<std::string>("init.pre_build_map_path", "");
    nh->declare_parameter<std::vector<double>>("init.pre_build_map_T", {0, 0, 0});
    nh->declare_parameter<std::vector<double>>("init.initial_base_link_T", std::vector<double>{});
    nh->declare_parameter<double>("init.pre_build_map_yaw", 0.0);
    nh->declare_parameter<int>("init.frames_skip_before_mapping", 0);

    nh->get_parameter<int>("system.tbb_max_thread_global", tbb_max_thread_global);
    nh->get_parameter("system.imu_wait_timeout_s", imu_wait_timeout_s);
    nh->get_parameter("prop_at_freq_of_imu", prop_at_freq_of_imu);
    nh->get_parameter("use_imu_as_input", use_imu_as_input);
    nh->get_parameter("check_satu", check_satu);
    nh->get_parameter("init_map_size", init_map_size);
    nh->get_parameter("space_down_sample", space_down_sample);
    nh->get_parameter("down_curve_rate_threshold", down_curve_rate_threshold);
    nh->get_parameter("mapping.satu_acc", satu_acc);
    nh->get_parameter("mapping.satu_gyro", satu_gyro);
    nh->get_parameter("mapping.acc_norm", acc_norm);
    nh->get_parameter("mapping.plane_thr", plane_thr);
    nh->get_parameter("point_filter_num", p_pre->point_filter_num);
    nh->get_parameter("common.lid_topic", lid_topic);
    nh->get_parameter("common.imu_topic", imu_topic);
    nh->get_parameter("common.vel_topic", vel_topic);
    nh->get_parameter("common.world_frame", world_frame);
    nh->get_parameter("ros_output.odom_topic", odom_topic);
    nh->get_parameter("ros_output.odom_imu_topic", odom_imu_topic);
    nh->get_parameter("ros_output.odom_lidar_topic", odom_lidar_topic);
    nh->get_parameter("ros_output.gravity_aligned_odom_topic", odom_gravity_aligned_topic);
    nh->get_parameter("ros_output.primary_pcl_topic", primary_pcl_topic);
    nh->get_parameter("ros_output.log_enable", ros_output_log_enable);
    nh->get_parameter("ros_output.log_file_path", ros_output_log_file_path);
    nh->get_parameter("pcd_save.map_file_path", map_file_path);
    nh->get_parameter("common.con_frame", con_frame);
    nh->get_parameter("common.con_frame_num", con_frame_num);
    nh->get_parameter("common.cut_frame", cut_frame);
    nh->get_parameter("common.time_diff_lidar_to_imu", time_diff_lidar_to_imu);
    nh->get_parameter("filter_size_surf", filter_size_surf_min);
    nh->get_parameter("filter_size_map", filter_size_map_min);
    nh->get_parameter("mapping.det_range", DET_RANGE);
    nh->get_parameter("mapping.fov_degree", fov_deg);
    nh->get_parameter("mapping.imu_en", imu_en);
    nh->get_parameter("mapping.vel_en", vel_en);
    nh->get_parameter("mapping.extrinsic_est_en", extrinsic_est_en);
    nh->get_parameter("mapping.lidar_meas_cov", laser_point_cov);
    nh->get_parameter("mapping.lidar_sigma_angle", laser_point_sigma_angle);
    nh->get_parameter("mapping.lidar_sigma_dist", laser_point_sigma_dist);
    nh->get_parameter("mapping.acc_cov_input", acc_cov_input);
    nh->get_parameter("mapping.vel_cov", vel_cov);
    nh->get_parameter("mapping.gyr_cov_input", gyr_cov_input);
    nh->get_parameter("mapping.gyr_cov_output", gyr_cov_output);
    nh->get_parameter("mapping.acc_cov_output", acc_cov_output);
    nh->get_parameter("mapping.jerk_cov_output", jerk_cov_output);
    nh->get_parameter("mapping.b_gyr_cov", b_gyr_cov);
    nh->get_parameter("mapping.b_acc_cov", b_acc_cov);
    nh->get_parameter("mapping.gravity_cov", gravity_cov);
    nh->get_parameter("mapping.imu_meas_acc_cov", imu_meas_acc_cov);
    nh->get_parameter("mapping.imu_meas_omg_cov", imu_meas_omg_cov);

    // double vel_meas_cov, chassis_angvel_meas_cov;
    nh->get_parameter("mapping.vel_meas_cov", vel_meas_cov);
    nh->get_parameter("mapping.chassis_angvel_meas_cov", chassis_angvel_meas_cov);

    nh->get_parameter("preprocess.blind", p_pre->blind);
    nh->get_parameter("preprocess.lidar_type", lidar_type);
    nh->get_parameter("preprocess.scan_line", p_pre->N_SCANS);
    nh->get_parameter("preprocess.scan_rate", p_pre->SCAN_RATE);
    nh->get_parameter("preprocess.timestamp_unit", p_pre->time_unit);
    nh->get_parameter("mapping.match_s", match_s);
    nh->get_parameter("mapping.gravity", gravity);
    nh->get_parameter("mapping.extrinsic_T_pl_wrt_base_link", extrinT_pl_wrt_base_link);
    nh->get_parameter("mapping.extrinsic_R_pl_wrt_base_link", extrinR_pl_wrt_base_link);
    nh->get_parameter("mapping.extrinsic_T_pl_wrt_imu", extrinT_pl_wrt_imu);
    nh->get_parameter("mapping.extrinsic_R_pl_wrt_imu", extrinR_pl_wrt_imu);
    nh->get_parameter("odometry.publish_odometry_without_downsample",
                      publish_odometry_without_downsample);
    nh->get_parameter("publish.path_en", path_en);
    nh->get_parameter("publish.scan_publish_en", scan_pub_en);
    nh->get_parameter("publish.accumulate_publish_en", accumulate_publish_en);
    nh->get_parameter("publish.extrinsic_log_enable", extrinsic_log_en);
    nh->get_parameter("runtime_pos_log_enable", runtime_pos_log);
    nh->get_parameter("pcd_save.pcd_save_en", pcd_save_en);
    nh->get_parameter("pcd_save.pcd_auto_save", pcd_auto_save);
    nh->get_parameter("pcd_save.interval", pcd_save_interval);
    nh->get_parameter("ivox_resolution", octVoxMap_options_.resolution);
    nh->get_parameter("ivox_nearby_type", ivox_nearby_type);

    nh->get_parameter("init.use_pre_build_map", use_pre_build_map);
    nh->get_parameter("init.pre_build_map_path", pre_build_map_path);
    nh->get_parameter("init.pre_build_map_T", pre_build_map_T);
    nh->get_parameter("init.initial_base_link_T", initial_base_link_T);
    nh->get_parameter("init.pre_build_map_yaw", pre_build_map_yaw);
    nh->get_parameter("init.frames_skip_before_mapping", frames_skip_before_mapping);

    if (!initial_base_link_T.empty() && initial_base_link_T.size() != 3)
    {
        RCLCPP_FATAL(nh->get_logger(), "init.initial_base_link_T must contain exactly 3 values");
        throw std::invalid_argument("init.initial_base_link_T must contain exactly 3 values");
    }
    if (!std::all_of(initial_base_link_T.begin(), initial_base_link_T.end(),
                     [](double value) { return std::isfinite(value); }))
    {
        RCLCPP_FATAL(nh->get_logger(), "init.initial_base_link_T values must be finite");
        throw std::invalid_argument("init.initial_base_link_T values must be finite");
    }

    // 重力方向参与初始化旋转，拒绝无法归一化的配置。
    if (gravity.size() != 3 ||
        !std::all_of(gravity.begin(), gravity.end(),
                     [](double value) { return std::isfinite(value); }))
    {
        throw std::invalid_argument("mapping.gravity must contain exactly 3 finite values");
    }
    const double gravity_squared_norm =
        gravity[0] * gravity[0] + gravity[1] * gravity[1] + gravity[2] * gravity[2];
    if (!std::isfinite(gravity_squared_norm) || gravity_squared_norm <= 0.0)
    {
        throw std::invalid_argument("mapping.gravity must have a finite nonzero norm");
    }
    p_imu->gravity_ << VEC_FROM_ARRAY(gravity);
    p_imu->expected_acc_norm = acc_norm;
    const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
    if (!positive(imu_wait_timeout_s))
        throw std::invalid_argument("system.imu_wait_timeout_s must be finite and positive");
    if (imu_frame.empty() || lidar_frame.empty() || reference_frame.empty() ||
        imu_frame == lidar_frame || imu_frame == reference_frame || lidar_frame == reference_frame ||
        !positive(acc_norm) || !positive(p_pre->max_scan_ms) ||
        !positive(p_imu->stationary_duration_s) || !positive(p_imu->stationary_gyro_rad_s) ||
        !positive(p_imu->stationary_accel_ratio) || !positive(p_imu->moving_gyro_rad_s) ||
        !positive(p_imu->moving_accel_dev_m_s2) || !positive(init_moving_velocity_std_m_s) ||
        !positive(init_moving_attitude_std_rad) || !positive(init_moving_gyro_bias_std_rad_s) ||
        !positive(init_moving_accel_bias_std_m_s2))
        throw std::invalid_argument("invalid G1 input frames or initialization thresholds");
    if (std::abs(gravity[0]) > 1e-8 || std::abs(gravity[1]) > 1e-8 || gravity[2] >= 0.0)
        throw std::invalid_argument("G1 gravity-aligned map requires vertical negative mapping.gravity");
    if (gravity_reference_frame.empty() || gravity_reference_frame == world_frame ||
        gravity_reference_frame == reference_frame || gravity_reference_frame == imu_frame ||
        gravity_reference_frame == lidar_frame)
        throw std::invalid_argument("common.gravity_reference_frame must be distinct from world and sensor frames");
    if (odom_gravity_aligned_topic.empty() || odom_gravity_aligned_topic == odom_topic ||
        odom_gravity_aligned_topic == odom_imu_topic || odom_gravity_aligned_topic == odom_lidar_topic)
        throw std::invalid_argument("ros_output.gravity_aligned_odom_topic must be distinct from other odometry topics");
}

// 将旋转矩阵转换为 roll、pitch、yaw，单位弧度；俯仰奇异位置将 yaw 置零。
Eigen::Matrix<double, 3, 1> SO3ToEuler(const SO3 &rot)
{
    double sy = sqrt(rot(0, 0) * rot(0, 0) + rot(1, 0) * rot(1, 0));
    bool singular = sy < 1e-6;
    double x, y, z;
    if (!singular)
    {
        x = atan2(rot(2, 1), rot(2, 2));
        y = atan2(-rot(2, 0), sy);
        z = atan2(rot(1, 0), rot(0, 0));
    }
    else
    {
        x = atan2(-rot(1, 2), rot(1, 1));
        y = atan2(-rot(2, 0), sy);
        z = 0;
    }
    Eigen::Matrix<double, 3, 1> ang(x, y, z);
    return ang;
}

// 打开调试矩阵与逐点 IMU 日志文件，向标准输出报告打开结果。
void open_file()
{

    fout_out.open(DEBUG_FILE_DIR("mat_out.txt"), ios::out);
    fout_imu_pbp.open(DEBUG_FILE_DIR("imu_pbp.txt"), ios::out);
    if (fout_out && fout_imu_pbp)
        cout << "~~~~" << ROOT_DIR << " file opened" << endl;
    else
        cout << "~~~~" << ROOT_DIR << " doesn't exist" << endl;
}

// 初始化 24 维状态协方差，并覆盖末端状态块的初始不确定度。
void reset_cov(Eigen::Matrix<double, 24, 24> &P_init)
{
    P_init = MD(24, 24)::Identity() * 0.1;
    P_init.block<3, 3>(21, 21) = MD(3, 3)::Identity() * 0.0001;
    P_init.block<6, 6>(15, 15) = MD(6, 6)::Identity() * 0.001;
}

// 初始化输出模型的 30 维状态协方差，姿态与末端状态块使用各自的初始量级。
void reset_cov_output(Eigen::Matrix<double, 30, 30> &P_init_output)
{
    P_init_output = MD(30, 30)::Identity() * 0.0001;

    P_init_output.block<3, 3>(3, 3) = MD(3, 3)::Identity() * 0.00001;

    P_init_output.block<3, 3>(21, 21) = MD(3, 3)::Identity() * 0.0001;
    // P_init_output.block<6, 6>(6, 6) = MD(6,6)::Identity() * 0.0001;
    P_init_output.block<6, 6>(24, 24) = MD(6, 6)::Identity() * 0.0000001;
}
