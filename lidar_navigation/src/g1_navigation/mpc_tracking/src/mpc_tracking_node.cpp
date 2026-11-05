// MpcTrackingNode 的实现。
// 控制周期 controlLoop() 的处理顺序:
//   1. 预测当前状态，计算机器人在轨迹上的投影时间。
//   2. 依次处理 gimbal_mode 守卫保持、狗洞 pre_time 等待，命中时发布保持命令并结束本周期。
//   3. 偏离轨迹过大时发布 /force_replan。
//   4. 可选地按命令历史把状态前推 delay_time，作为 MPC 初始状态。
//   5. 构造参考，第一次求解 MPC，用其速度修正参考后第二次求解，第二次结果换算后发布。
// 文件后半部分是狗洞 mask 判断、伸缩标志生成和轨迹拥挤程度判断。
#include "mpc_tracking/mpc_tracking_node.hpp"

#include <chrono>
#include <memory>
#include <limits>
#include <cmath>
#include <algorithm>
#include <exception>
#include <utility>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

using std::placeholders::_1;

namespace
{
// 把参数中的文件路径解析为可打开的路径。
// 空路径和绝对路径原样返回；package://pkg/rest 解析为 pkg 的 share 目录下的 rest；
// 其他相对路径解析为 default_package 的 share 目录下的路径。
// 包不存在时 get_package_share_directory 抛出异常，此时返回原始路径，由调用方的读取失败处理。
std::string resolvePackagePath(const std::string &path, const std::string &default_package)
{
    if (path.empty() || path.front() == '/')
    {
        return path;
    }

    const std::string prefix = "package://";
    try
    {
        if (path.compare(0, prefix.size(), prefix) == 0)
        {
            const std::string rest = path.substr(prefix.size());
            const size_t slash = rest.find('/');
            if (slash == std::string::npos)
            {
                return path;
            }
            return ament_index_cpp::get_package_share_directory(rest.substr(0, slash)) + "/" +
                   rest.substr(slash + 1);
        }

        return ament_index_cpp::get_package_share_directory(default_package) + "/" + path;
    }
    catch (const std::exception &)
    {
        return path;
    }
}

// 由 map 系速度方向得到期望机体航向 (rad)，即速度矢量的方位角，零速度时返回 atan2(0, 0) = 0。
double trajectoryYawToBodyYaw(const Eigen::Vector2d &velocity)
{
    // return std::atan2(velocity(1), velocity(0)) - M_PI / 2.0;
    return std::atan2(velocity(1), velocity(0));
}
}

// 把角度 (rad) 归一化到 [-pi, pi)。
inline double normalizeAngle(double angle)
{
    angle = fmod(angle + M_PI, 2 * M_PI);
    if (angle < 0)
        angle += 2 * M_PI;
    return angle - M_PI;
}

// 构造流程: 声明并读取参数，校验并修正不合理取值，生成狗洞 mask 与预测网格，
// 创建发布器、订阅器和控制定时器，用预测网格初始化 MPC，最后配置力滤波器。
// 参数的含义、单位和取值范围见 config/mpc_param.yaml。
MpcTrackingNode::MpcTrackingNode()
    : Node("mpc_tracking_node"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_)
{
    // G1 的参考点为雷达，使用显式 frame 与时间契约；本节点只发布计算候选。
    world_frame_ = this->declare_parameter<std::string>("frames.world", "map");
    body_frame_ = this->declare_parameter<std::string>("frames.body", "g1_lidar_base");
    const auto configured_command_reference =
        this->declare_parameter<std::string>("frames.command_reference", "g1_mpc_reference");
    command_reference_frame_ = body_frame_;
    if (configured_command_reference != body_frame_)
    {
        RCLCPP_WARN(this->get_logger(),
                    "Ignoring legacy frames.command_reference=%s; CmdVelOri is published in %s",
                    configured_command_reference.c_str(), body_frame_.c_str());
    }
    odom_timeout_s_ = this->declare_parameter<double>("controller.odom_timeout_s", 0.5);
    visualization_z_m_ = this->declare_parameter<double>("visualization.z_m", 0.0);
    const std::string map_velocity_topic =
        this->declare_parameter<std::string>("pub.map_velocity_topic", "/g1/mpc/map_velocity");
    if (world_frame_.empty() || body_frame_.empty() || command_reference_frame_.empty() ||
        !std::isfinite(odom_timeout_s_) || odom_timeout_s_ <= 0.0 ||
        !std::isfinite(visualization_z_m_))
    {
        throw std::invalid_argument("Invalid frame, odom_timeout_s or visualization.z_m parameter");
    }
    // 声明参数，第二个实参是参数文件未提供该项时使用的默认值
    // mpc.*: 预测步数、步长网格、物理量和限幅
    this->declare_parameter("mpc.max_horizon", 20);
    this->declare_parameter("mpc.dt", 0.1);
    this->declare_parameter("mpc.inertial_z", 1.0);
    this->declare_parameter("mpc.mass", 28.0);
    this->declare_parameter("mpc.max_force", 50.0);
    this->declare_parameter("mpc.max_torque", 1.0);
    this->declare_parameter("mpc.enable_variable_dt", false);
    this->declare_parameter("mpc.dt_ref", 0.05);
    this->declare_parameter<std::vector<int64_t>>("mpc.variable_dt_steps", std::vector<int64_t>{});
    this->declare_parameter<std::vector<double>>("mpc.variable_dt_values", std::vector<double>{});

    // controller.*: 控制周期、延迟补偿、狗洞逻辑和跟踪阈值
    this->declare_parameter("controller.timer_interval", 0.1);
    this->declare_parameter("controller.delay_time", 0.2);
    this->declare_parameter("controller.enable_delay_buffer_compensation", false);
    this->declare_parameter("controller.buffer_horizon_time", 0.6);
    this->declare_parameter("controller.lock_propagation_dt", 0.1);
    this->declare_parameter("controller.buffer_velocity_blend", 0.5);
    this->declare_parameter("controller.keep_legacy_delay_steps_fallback", true);
    this->declare_parameter("controller.cross_hole.enable", false);
    this->declare_parameter("controller.cross_hole.image_path",
                            std::string("config/cross_hole.png"));
    this->declare_parameter("controller.cross_hole.image_origin_m",
                            std::vector<double>{-14.1, -7.6});
    this->declare_parameter("controller.cross_hole.image_resolution_m_per_pixel", 0.05);
    this->declare_parameter("controller.cross_hole.black_threshold", 128);
    this->declare_parameter("controller.cross_hole.hold_dilate_px", 4);
    this->declare_parameter("controller.cross_hole.stale_traj_timeout", 0.35);
    this->declare_parameter("controller.cross_hole.enable_pretime_wait", true);
    this->declare_parameter("controller.cross_hole.pre_time", 1.0);
    this->declare_parameter("controller.cross_hole.velocity_scale", 1.0);
    this->declare_parameter("controller.cross_hole.enable_gimbal_stow_guard", true);
    this->declare_parameter("controller.cross_hole.gimbal_stow_guard_time", 0.35);
    this->declare_parameter("controller.cross_hole.gimbal_mode_timeout", 0.2);
    this->declare_parameter("controller.cross_hole.gimbal_mode_stowed_value", 3);
    this->declare_parameter("controller.lowpass_yaw_alpha", 0.0);
    this->declare_parameter("controller.stop_threshold", 0.1);
    this->declare_parameter("controller.close_threshold", 0.2);
    this->declare_parameter("controller.min_project_time", 0.2);
    this->declare_parameter("controller.min_lin_vel", 0.1);
    this->declare_parameter("controller.enable_crowded_reverse_yaw", false);
    this->declare_parameter("controller.final_yaw_tolerance_deg", 15.0);
    this->declare_parameter("controller.final_yaw_kp", 1.5);
    this->declare_parameter("controller.final_yaw_rate_max", 0.6);

    // replan.*: 偏离轨迹时的重规划请求
    this->declare_parameter("replan.deviation_threshold", 1.0);
    this->declare_parameter("replan.cooldown", 2.0);
    this->declare_parameter("replan.consider_previous_trajectory", true);

    // Foxy 要求模板声明提供默认值；空向量只用于声明，读取后按必填参数校验。
    this->declare_parameter<std::vector<double>>("mpc.q_weight", std::vector<double>{});
    this->declare_parameter<std::vector<double>>("mpc.r_weight", std::vector<double>{});

    // pub.*、sub.*: 话题名
    this->declare_parameter("pub.cmd_vel_ori_topic", "/g1/cmd_vel_ori");
    this->declare_parameter("pub.predict_path_topic", "/g1/predict_path");
    this->declare_parameter("pub.received_traj_marker_topic", "/g1/controller/received_trajectory");
    this->declare_parameter("pub.planned_traj_marker_topic", "/g1/controller/planned_trajectory");
    this->declare_parameter("pub.mpc_expected_traj_marker_topic",
                            "/g1/controller/mpc_expected_trajectory");
    this->declare_parameter("pub.target_pose_topic", "/g1/mpc_target_pose");
    this->declare_parameter("sub.odom_topic", "/Odometry");
    this->declare_parameter("sub.vel_topic", "/robot/twist_stamped");
    this->declare_parameter("sub.minco_traj_topic", "minco_trajectory");
    this->declare_parameter("sub.gimbal_mode_topic", "/mcu_bridge/gimbal_mode");

    // force_filter.*: 力前馈滤波，force 组用于 f_x、f_y，torque 组用于 tau_z
    this->declare_parameter("force_filter.enable", true);
    this->declare_parameter("force_filter.force_gain", 1.0);
    this->declare_parameter("force_filter.force.spike_threshold", 30.0);
    this->declare_parameter("force_filter.force.ramp_rate", 300.0);
    this->declare_parameter("force_filter.force.fc_base", 10.0);
    this->declare_parameter("force_filter.force.fc_min", 6.0);
    this->declare_parameter("force_filter.force.fc_max", 20.0);
    this->declare_parameter("force_filter.force.adapt_gain", 0.1);
    this->declare_parameter("force_filter.force.rate_limit", 150.0);
    this->declare_parameter("force_filter.force.deadzone", 0.5);
    this->declare_parameter("force_filter.torque.spike_threshold", 2.0);
    this->declare_parameter("force_filter.torque.ramp_rate", 20.0);
    this->declare_parameter("force_filter.torque.fc_base", 10.0);
    this->declare_parameter("force_filter.torque.fc_min", 6.0);
    this->declare_parameter("force_filter.torque.fc_max", 20.0);
    this->declare_parameter("force_filter.torque.adapt_gain", 0.5);
    this->declare_parameter("force_filter.torque.rate_limit", 10.0);
    this->declare_parameter("force_filter.torque.deadzone", 0.05);

    // 读取 mpc.*，整数数组参数转换为 int 向量
    max_horizon_ = this->get_parameter("mpc.max_horizon").as_int();
    dt_ = this->get_parameter("mpc.dt").as_double();
    inertial_z_ = this->get_parameter("mpc.inertial_z").as_double();
    mass_ = this->get_parameter("mpc.mass").as_double();
    max_force_ = this->get_parameter("mpc.max_force").as_double();
    max_torque_ = this->get_parameter("mpc.max_torque").as_double();
    enable_variable_dt_ = this->get_parameter("mpc.enable_variable_dt").as_bool();
    dt_ref_ = this->get_parameter("mpc.dt_ref").as_double();
    const std::vector<int64_t> variable_dt_steps_param =
        this->get_parameter("mpc.variable_dt_steps").as_integer_array();
    variable_dt_steps_.clear();
    variable_dt_steps_.reserve(variable_dt_steps_param.size());
    for (const auto step : variable_dt_steps_param)
    {
        variable_dt_steps_.push_back(static_cast<int>(step));
    }
    variable_dt_values_ = this->get_parameter("mpc.variable_dt_values").as_double_array();

    // 读取 controller.*
    timer_interval_ = this->get_parameter("controller.timer_interval").as_double();
    delay_time_ = this->get_parameter("controller.delay_time").as_double();
    enable_delay_buffer_compensation_ =
        this->get_parameter("controller.enable_delay_buffer_compensation").as_bool();
    buffer_horizon_time_ = this->get_parameter("controller.buffer_horizon_time").as_double();
    lock_propagation_dt_ = this->get_parameter("controller.lock_propagation_dt").as_double();
    buffer_velocity_blend_ = this->get_parameter("controller.buffer_velocity_blend").as_double();
    keep_legacy_delay_steps_fallback_ =
        this->get_parameter("controller.keep_legacy_delay_steps_fallback").as_bool();
    cross_hole_enable_ = this->get_parameter("controller.cross_hole.enable").as_bool();
    cross_hole_image_path_ = this->get_parameter("controller.cross_hole.image_path").as_string();
    const std::vector<double> cross_hole_origin =
        this->get_parameter("controller.cross_hole.image_origin_m").as_double_array();
    // 原点列表不足两项时保留头文件中的默认值
    if (cross_hole_origin.size() >= 2)
    {
        cross_hole_image_origin_ = Eigen::Vector2d(cross_hole_origin[0], cross_hole_origin[1]);
    }
    cross_hole_image_resolution_ =
        this->get_parameter("controller.cross_hole.image_resolution_m_per_pixel").as_double();
    cross_hole_black_threshold_ =
        this->get_parameter("controller.cross_hole.black_threshold").as_int();
    cross_hole_hold_dilate_px_ =
        this->get_parameter("controller.cross_hole.hold_dilate_px").as_int();
    cross_hole_stale_traj_timeout_ =
        this->get_parameter("controller.cross_hole.stale_traj_timeout").as_double();
    cross_hole_pretime_wait_enable_ =
        this->get_parameter("controller.cross_hole.enable_pretime_wait").as_bool();
    cross_hole_pre_time_ =
        std::max(0.0, this->get_parameter("controller.cross_hole.pre_time").as_double());
    cross_hole_velocity_scale_ =
        this->get_parameter("controller.cross_hole.velocity_scale").as_double();
    // 速度缩放系数必须是非负有限值，否则告警并回退为 1.0
    if (!std::isfinite(cross_hole_velocity_scale_) || cross_hole_velocity_scale_ < 0.0)
    {
        RCLCPP_WARN(this->get_logger(),
                    "Invalid controller.cross_hole.velocity_scale %.3f, falling back to 1.0",
                    cross_hole_velocity_scale_);
        cross_hole_velocity_scale_ = 1.0;
    }
    // gimbal_mode 守卫的时间参数取不小于 0，模式取值截断到 UInt8 范围 [0, 255]
    cross_hole_gimbal_stow_guard_enable_ =
        this->get_parameter("controller.cross_hole.enable_gimbal_stow_guard").as_bool();
    cross_hole_gimbal_stow_guard_time_ = std::max(
        0.0, this->get_parameter("controller.cross_hole.gimbal_stow_guard_time").as_double());
    cross_hole_gimbal_mode_timeout_ =
        std::max(0.0, this->get_parameter("controller.cross_hole.gimbal_mode_timeout").as_double());
    gimbal_mode_stowed_value_ = static_cast<uint8_t>(std::clamp<int64_t>(
        this->get_parameter("controller.cross_hole.gimbal_mode_stowed_value").as_int(), 0, 255));
    lowpass_yaw_alpha_ = this->get_parameter("controller.lowpass_yaw_alpha").as_double();
    stop_threshold_ = this->get_parameter("controller.stop_threshold").as_double();
    close_threshold_ = this->get_parameter("controller.close_threshold").as_double();
    min_project_time_ = this->get_parameter("controller.min_project_time").as_double();
    min_lin_vel_ = this->get_parameter("controller.min_lin_vel").as_double();
    enable_crowded_reverse_yaw_ =
        this->get_parameter("controller.enable_crowded_reverse_yaw").as_bool();
    const double final_yaw_tolerance_deg =
        this->get_parameter("controller.final_yaw_tolerance_deg").as_double();
    final_yaw_tolerance_rad_ = final_yaw_tolerance_deg * M_PI / 180.0;
    final_yaw_kp_ = this->get_parameter("controller.final_yaw_kp").as_double();
    final_yaw_rate_max_ = this->get_parameter("controller.final_yaw_rate_max").as_double();
    if (!std::isfinite(final_yaw_tolerance_rad_) || final_yaw_tolerance_rad_ < 10.0 * M_PI / 180.0 ||
        final_yaw_tolerance_rad_ > 20.0 * M_PI / 180.0 || !std::isfinite(final_yaw_kp_) ||
        final_yaw_kp_ <= 0.0 || !std::isfinite(final_yaw_rate_max_) || final_yaw_rate_max_ <= 0.0)
    {
        throw std::invalid_argument(
            "controller final yaw parameters require tolerance 10..20 degrees and positive finite gains");
    }

    // 读取 replan.*，冷却计时从节点启动时刻开始
    replan_deviation_threshold_ = this->get_parameter("replan.deviation_threshold").as_double();
    replan_cooldown_ = this->get_parameter("replan.cooldown").as_double();
    replan_consider_previous_trajectory_ =
        this->get_parameter("replan.consider_previous_trajectory").as_bool();
    last_replan_time_ = this->now();

    // 状态前推步长不得小于控制周期，融合比例限制在 [0, 1]
    if (lock_propagation_dt_ < timer_interval_)
    {
        RCLCPP_WARN(
            this->get_logger(),
            "lock_propagation_dt %.4f is smaller than timer_interval %.4f, clamping to timer_interval for stability",
            lock_propagation_dt_, timer_interval_);
        lock_propagation_dt_ = timer_interval_;
    }
    buffer_velocity_blend_ = std::clamp(buffer_velocity_blend_, 0.0, 1.0);
    // 加载 mask 图，生成预测网格，并求出 delay_time_ 对应的网格步序号
    loadCrossHoleMask();
    buildMpcTimeGrid();
    delay_index_ = findTimeGridIndex(delay_time_);

    std::vector<double> q_weight_vec = this->get_parameter("mpc.q_weight").as_double_array();
    std::vector<double> r_weight_vec = this->get_parameter("mpc.r_weight").as_double_array();
    const auto valid_weight = [](double value) { return std::isfinite(value) && value >= 0.0; };
    if (q_weight_vec.size() != 6 ||
        !std::all_of(q_weight_vec.begin(), q_weight_vec.end(), valid_weight))
    {
        throw std::invalid_argument("mpc.q_weight requires exactly 6 finite nonnegative values");
    }
    if (r_weight_vec.size() != 3 ||
        !std::all_of(r_weight_vec.begin(), r_weight_vec.end(), valid_weight))
    {
        throw std::invalid_argument("mpc.r_weight requires exactly 3 finite nonnegative values");
    }

    cmd_vel_ori_topic_ = this->get_parameter("pub.cmd_vel_ori_topic").as_string();
    predict_path_topic_ = this->get_parameter("pub.predict_path_topic").as_string();
    received_traj_marker_topic_ = this->get_parameter("pub.received_traj_marker_topic").as_string();
    planned_traj_marker_topic_ = this->get_parameter("pub.planned_traj_marker_topic").as_string();
    mpc_expected_traj_marker_topic_ =
        this->get_parameter("pub.mpc_expected_traj_marker_topic").as_string();
    target_pose_topic_ = this->get_parameter("pub.target_pose_topic").as_string();
    odom_topic_ = this->get_parameter("sub.odom_topic").as_string();
    vel_topic_ = this->get_parameter("sub.vel_topic").as_string();
    minco_traj_topic_ = this->get_parameter("sub.minco_traj_topic").as_string();
    gimbal_mode_topic_ = this->get_parameter("sub.gimbal_mode_topic").as_string();

    // 创建发布器，队列深度均为 10。/force_replan 的话题名固定，不经参数配置
    cmd_vel_ori_pub_ =
        this->create_publisher<plan_interfaces::msg::CmdVelOri>(cmd_vel_ori_topic_, 10);
    map_velocity_pub_ =
        this->create_publisher<geometry_msgs::msg::TwistStamped>(map_velocity_topic, 10);
    predict_path_pub_ = this->create_publisher<nav_msgs::msg::Path>(predict_path_topic_, 10);
    received_traj_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::Marker>(received_traj_marker_topic_, 10);
    planned_traj_marker_pub_ =
        this->create_publisher<visualization_msgs::msg::Marker>(planned_traj_marker_topic_, 10);
    mpc_expected_traj_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        mpc_expected_traj_marker_topic_, 10);
    target_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(target_pose_topic_,
                                                                               10);

    force_replan_pub_ = this->create_publisher<std_msgs::msg::Empty>("/force_replan", 10);

    // 创建订阅器。里程计与速度使用 SensorDataQoS，轨迹使用深度 10 的默认 QoS。
    // 里程计在回调中按 frame_id 变换到 map，因此不要求其 frame 与轨迹一致。
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_,
        rclcpp::
            SensorDataQoS(), // TODO: check if the odometry is in the same frame as the trajectory
        std::bind(&MpcTrackingNode::odomCallback, this, _1));
    vel_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
        vel_topic_,
        rclcpp::
            SensorDataQoS(), // TODO: check if the odometry is in the same frame as the trajectory
        std::bind(&MpcTrackingNode::velCallback, this, _1));
    minco_sub_ = this->create_subscription<plan_interfaces::msg::MincoTrajectory>(
        minco_traj_topic_, 10, std::bind(&MpcTrackingNode::mincoCallback, this, _1));
    gimbal_mode_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
        gimbal_mode_topic_, rclcpp::SensorDataQoS(),
        std::bind(&MpcTrackingNode::gimbalModeCallback, this, _1));

    // 创建控制定时器，周期为 timer_interval_ 换算后的整数毫秒
    control_timer_ = this->create_wall_timer(std::chrono::milliseconds(int(timer_interval_ * 1000)),
                                             std::bind(&MpcTrackingNode::controlLoop, this));

    // 权重向量已完成维度与数值校验，按状态和控制量顺序复制。
    Eigen::VectorXd q_weight = Eigen::VectorXd::Zero(6);
    for (size_t i = 0; i < q_weight_vec.size(); i++)
    {
        q_weight(i) = q_weight_vec[i];
    }
    Eigen::VectorXd r_weight = Eigen::VectorXd::Zero(3);
    for (size_t i = 0; i < r_weight_vec.size(); i++)
    {
        r_weight(i) = r_weight_vec[i];
    }

    // Initialize the MPC controller with the configured prediction time grid.
    mpc_.init(max_horizon_, mpc_dt_sequence_, dt_ref_, q_weight, r_weight, inertial_z_, mass_,
              max_force_, max_torque_, enable_variable_dt_);

    // Initialize force filter
    force_filter_enable_ = this->get_parameter("force_filter.enable").as_bool();
    force_gain_ = this->get_parameter("force_filter.force_gain").as_double();
    RCLCPP_INFO(this->get_logger(), "Force gain: %.2f", force_gain_);
    if (force_filter_enable_)
    {
        double sample_freq = 1.0 / timer_interval_; // Control frequency

        // Force filter config
        AdaptiveForceFilter::Config force_config;
        force_config.spike_threshold =
            this->get_parameter("force_filter.force.spike_threshold").as_double();
        force_config.ramp_rate = this->get_parameter("force_filter.force.ramp_rate").as_double();
        force_config.fc_base = this->get_parameter("force_filter.force.fc_base").as_double();
        force_config.fc_min = this->get_parameter("force_filter.force.fc_min").as_double();
        force_config.fc_max = this->get_parameter("force_filter.force.fc_max").as_double();
        force_config.adapt_gain = this->get_parameter("force_filter.force.adapt_gain").as_double();
        force_config.rate_limit = this->get_parameter("force_filter.force.rate_limit").as_double();
        force_config.deadzone = this->get_parameter("force_filter.force.deadzone").as_double();
        force_config.sample_freq = sample_freq;
        force_config.value_max = max_force_;

        // Torque filter config
        AdaptiveForceFilter::Config torque_config;
        torque_config.spike_threshold =
            this->get_parameter("force_filter.torque.spike_threshold").as_double();
        torque_config.ramp_rate = this->get_parameter("force_filter.torque.ramp_rate").as_double();
        torque_config.fc_base = this->get_parameter("force_filter.torque.fc_base").as_double();
        torque_config.fc_min = this->get_parameter("force_filter.torque.fc_min").as_double();
        torque_config.fc_max = this->get_parameter("force_filter.torque.fc_max").as_double();
        torque_config.adapt_gain =
            this->get_parameter("force_filter.torque.adapt_gain").as_double();
        torque_config.rate_limit =
            this->get_parameter("force_filter.torque.rate_limit").as_double();
        torque_config.deadzone = this->get_parameter("force_filter.torque.deadzone").as_double();
        torque_config.sample_freq = sample_freq;
        torque_config.value_max = max_torque_;

        force_filter_.init(force_config, torque_config);
        RCLCPP_INFO(this->get_logger(), "Force filter enabled with fc_base=%.1f Hz",
                    force_config.fc_base);
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), "Force filter disabled");
    }

    RCLCPP_INFO(
        this->get_logger(),
        "Delay buffer compensation: %s, delay_time=%.3f, buffer_horizon=%.3f, lock_dt=%.3f, vel_blend=%.2f, legacy_fallback=%s",
        enable_delay_buffer_compensation_ ? "enabled" : "disabled", delay_time_,
        buffer_horizon_time_, lock_propagation_dt_, buffer_velocity_blend_,
        keep_legacy_delay_steps_fallback_ ? "true" : "false");
    RCLCPP_INFO(this->get_logger(),
                "MPC time grid: %s, horizon=%d, total_time=%.3f, delay_index=%d",
                enable_variable_dt_ ? "variable" : "fixed", max_horizon_,
                mpc_cumulative_time_.empty() ? max_horizon_ * dt_ : mpc_cumulative_time_.back(),
                delay_index_);
}

void MpcTrackingNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    try
    {
        const rclcpp::Time stamp(msg->header.stamp);
        const double age = (this->now() - stamp).seconds();
        if (msg->header.frame_id.empty() || msg->child_frame_id != body_frame_ ||
            stamp.nanoseconds() == 0 || age < -0.05 || age > odom_timeout_s_ ||
            (odom_time_.nanoseconds() != 0 && stamp <= odom_time_))
        {
            receive_odom_ = false;
            vel_buffer_.clear();
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                "Rejected odometry frame or timestamp: parent=%s child=%s age=%.3f",
                                msg->header.frame_id.c_str(), msg->child_frame_id.c_str(), age);
            return;
        }
        auto odom_transformed = *msg;
        // 位姿变换到世界系，twist 按标准 Odometry 契约保持在 child frame。
        if (msg->header.frame_id != world_frame_)
        {
            auto transformStamped =
                tf_buffer_.lookupTransform(world_frame_, msg->header.frame_id, msg->header.stamp,
                                           rclcpp::Duration::from_seconds(0.0));
            odom_transformed = customDoTransform(*msg, transformStamped);
        }

        const auto &q = odom_transformed.pose.pose.orientation;
        const auto &linear = odom_transformed.twist.twist.linear;
        const auto &angular = odom_transformed.twist.twist.angular;
        const Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
        const Eigen::Vector3d planar_velocity = g1_navigation::planarVelocityInWorld(
            orientation, {linear.x, linear.y, linear.z}, {angular.x, angular.y, angular.z});
        if (!std::isfinite(odom_transformed.pose.pose.position.x) ||
            !std::isfinite(odom_transformed.pose.pose.position.y))
        {
            throw std::invalid_argument("Non-finite odometry position");
        }
        current_state_(0) = odom_transformed.pose.pose.position.x;
        current_state_(1) = odom_transformed.pose.pose.position.y;
        current_state_(2) = tf2::getYaw(odom_transformed.pose.pose.orientation);
        odom_time_ = msg->header.stamp;
        current_state_.tail<3>() = planar_velocity;

        VelocityRecord record;
        record.stamp = msg->header.stamp;
        record.vx = planar_velocity.x();
        record.vy = planar_velocity.y();
        record.v_yaw = planar_velocity.z();
        vel_buffer_.push_back(record);
        // 只保留预测所需的最近窗口，未收到轨迹时同样有界。
        while (vel_buffer_.size() > 1 &&
               (stamp - vel_buffer_.front().stamp).seconds() > odom_timeout_s_)
        {
            vel_buffer_.pop_front();
        }
        odom_received_at_ = std::chrono::steady_clock::now();
        receive_odom_ = true;
    }
    catch (const std::exception &ex)
    {
        receive_odom_ = false;
        vel_buffer_.clear();
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                            "Rejected odometry: %s", ex.what());
        return;
    }
}

void MpcTrackingNode::velCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
    if (!receive_odom_)
        return;

    receive_vel_ = true;
}

void MpcTrackingNode::gimbalModeCallback(const std_msgs::msg::UInt8::SharedPtr msg)
{
    latest_gimbal_mode_ = msg->data;
    latest_gimbal_mode_time_ = this->now();
    receive_gimbal_mode_ = true;
}

void MpcTrackingNode::mincoCallback(const plan_interfaces::msg::MincoTrajectory::SharedPtr msg)
{
    if (msg->header.frame_id != world_frame_)
    {
        RCLCPP_WARN(this->get_logger(), "Rejected trajectory frame %s, expected %s",
                    msg->header.frame_id.c_str(), world_frame_.c_str());
        receive_traj_ = false;
        return;
    }
    // Extract the trajectory parameters

    // Extract the head and tail (Position, Velocity, Acceleration)
    MincoTraj_Params traj_params;
    for (int i = 0; i < 2; i++)
    {
        traj_params.headPVA(i, 0) = msg->head_position[i];
        traj_params.headPVA(i, 1) = msg->head_velocity[i];
        traj_params.headPVA(i, 2) = msg->head_acceleration[i];
        traj_params.tailPVA(i, 0) = msg->tail_position[i];
        traj_params.tailPVA(i, 1) = msg->tail_velocity[i];
        traj_params.tailPVA(i, 2) = msg->tail_acceleration[i];
    }

    // Extract the number of pieces, via points, and corresponding times
    traj_params.pieceNum = msg->piece_n;
    if (traj_params.pieceNum <= 0)
    {
        receive_traj_ = false;
        RCLCPP_WARN(this->get_logger(), "Received invalid MINCO trajectory: piece_n=%d",
                    traj_params.pieceNum);
        return;
    }

    const int expected_point_count = traj_params.pieceNum - 1;
    if (static_cast<int>(msg->points.size()) != expected_point_count ||
        static_cast<int>(msg->times.size()) != traj_params.pieceNum)
    {
        receive_traj_ = false;
        RCLCPP_WARN(this->get_logger(),
                    "Received inconsistent MINCO trajectory sizes: piece_n=%d points=%zu times=%zu",
                    traj_params.pieceNum, msg->points.size(), msg->times.size());
        return;
    }

    traj_params.points.resize(2, traj_params.pieceNum - 1);
    traj_params.times.resize(traj_params.pieceNum);
    traj_is_spacious_.resize(traj_params.pieceNum - 1);
    for (int i = 0; i < expected_point_count; i++)
    {
        traj_params.points(0, i) = msg->points[i].x;
        traj_params.points(1, i) = msg->points[i].y;
        traj_is_spacious_[i] =
            i < static_cast<int>(msg->is_point_spacious.size()) ? msg->is_point_spacious[i] : 1;
    }
    for (int i = 0; i < traj_params.pieceNum; i++)
    {
        traj_params.times[i] = msg->times[i];
    }
    if (!traj_params.headPVA.allFinite() || !traj_params.tailPVA.allFinite() ||
        !traj_params.points.allFinite() || !traj_params.times.allFinite() ||
        (traj_params.times.array() <= 0.0).any() || !std::isfinite(msg->terminal_yaw))
    {
        RCLCPP_WARN(this->get_logger(), "Rejected MINCO non-finite values or non-positive durations");
        receive_traj_ = false;
        return;
    }

    std::vector<std::pair<double, double>> new_cross_hole_active_intervals;
    const size_t interval_count = std::min(msg->cross_hole_active_start_times.size(),
                                           msg->cross_hole_active_end_times.size());
    new_cross_hole_active_intervals.reserve(interval_count);
    for (size_t i = 0; i < interval_count; ++i)
    {
        const double start = msg->cross_hole_active_start_times[i];
        const double end = msg->cross_hole_active_end_times[i];
        if (std::isfinite(start) && std::isfinite(end) && end > start)
        {
            new_cross_hole_active_intervals.emplace_back(start, end);
        }
    }
    std::sort(new_cross_hole_active_intervals.begin(), new_cross_hole_active_intervals.end());

    std::vector<CrossHoleRawInterval> new_cross_hole_raw_intervals;
    const size_t raw_interval_count =
        std::min(msg->cross_hole_enter_times.size(), msg->cross_hole_exit_times.size());
    new_cross_hole_raw_intervals.reserve(raw_interval_count);
    for (size_t i = 0; i < raw_interval_count; ++i)
    {
        const double enter = msg->cross_hole_enter_times[i];
        const double exit = msg->cross_hole_exit_times[i];
        if (std::isfinite(enter) && std::isfinite(exit) && exit > enter && enter >= -1e-6)
        {
            CrossHoleRawInterval interval;
            interval.enter_time = enter;
            interval.exit_time = exit;
            new_cross_hole_raw_intervals.push_back(interval);
        }
    }
    cross_hole_active_intervals_ = std::move(new_cross_hole_active_intervals);

    // Update the trajectory
    minco_.setConditions(traj_params.headPVA, traj_params.tailPVA, traj_params.pieceNum);
    minco_.setParameters(traj_params.points, traj_params.times);
    minco_.getTrajectory(traj_);

    for (auto &interval : new_cross_hole_raw_intervals)
    {
        interval.event_key = makeCrossHoleEventKey(interval.enter_time, interval.exit_time);
    }
    std::sort(new_cross_hole_raw_intervals.begin(), new_cross_hole_raw_intervals.end(),
              [](const CrossHoleRawInterval &a, const CrossHoleRawInterval &b)
              {
                  return a.enter_time < b.enter_time;
              });
    cross_hole_raw_intervals_ = std::move(new_cross_hole_raw_intervals);
    terminal_yaw_ = normalizeAngle(msg->terminal_yaw);
    terminal_yaw_valid_ = true;

    // Record the start time
    traj_time_ = msg->header.stamp;
    receive_traj_ = true;

    visualizeReceivedTrajectory();

    // --- Save the complete reference path (head, via points, tail) ---
    // and build a cumulative time vector for projection-based desired time calculation.
    // Here we assume the head time is 0 and msg->times contains incremental durations.
    ref_points_.clear();
    ref_times_.clear();

    // Add head position (x, y)
    ref_points_.push_back(Eigen::Vector2d(msg->head_position[0], msg->head_position[1]));

    // Add via points from the received message
    for (const auto &pt : msg->points)
    {
        ref_points_.push_back(Eigen::Vector2d(pt.x, pt.y));
    }

    // Add tail position
    ref_points_.push_back(Eigen::Vector2d(msg->tail_position[0], msg->tail_position[1]));

    // Build a cumulative times vector (head starts at 0)
    double cumulative_time = 0.0;
    ref_times_.push_back(cumulative_time); // head time
    for (size_t i = 0; i < msg->times.size(); i++)
    {
        cumulative_time += msg->times[i];
        ref_times_.push_back(cumulative_time);
    }
    // --- End of new code

    RCLCPP_INFO(this->get_logger(), "Received a trajectory");
    replan_local_active_ = false;
}

void MpcTrackingNode::controlLoop()
{
    if (!receive_traj_ || !receive_odom_)
    {
        if (candidate_nonzero_)
        {
            publishSafeZeroCommand(this->now(), current_state_.head<3>(), SPACIOUS, 0);
        }
        return;
    }

    auto time_now = this->now();
    const double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - odom_received_at_).count();
    const double stamp_age = (time_now - odom_time_).seconds();
    if (elapsed > odom_timeout_s_ || stamp_age > odom_timeout_s_ || stamp_age < -0.05)
    {
        publishSafeZeroCommand(time_now, current_state_.head<3>(), SPACIOUS, 0);
        receive_odom_ = false;
        vel_buffer_.clear();
        pending_command_buffer_.clear();
        RCLCPP_WARN(this->get_logger(), "Odometry expired; MPC candidate reset to zero");
        return;
    }
    prunePendingCommandBuffer(time_now);

    Eigen::Matrix<double, 6, 1> predicted_state_now = buildCurrentPredictedState(time_now);
    Eigen::Vector3d latest_pos_ori = predicted_state_now.head<3>();
    Eigen::Vector3d latest_vel = predicted_state_now.tail<3>();

    // Calculate the projected time along the trajectory
    double open_loop_time = (time_now - traj_time_).seconds();
    double projected_time = calculateProjectedTime(latest_pos_ori, open_loop_time);

    if (shouldHoldForCrossHoleGimbalStow(projected_time, latest_pos_ori, time_now))
    {
        publishCrossHoleGimbalStowHoldCommand(time_now, latest_pos_ori);
        return;
    }

    if (updateCrossHolePreTimeWait(projected_time, latest_pos_ori, time_now) ||
        isCrossHolePreTimeWaitActive(time_now))
    {
        publishCrossHolePreTimeWaitCommand(time_now, latest_pos_ori);
        return;
    }

    if (replan_deviation_threshold_ > 0.0)
    {
        const double total_dur = traj_.getTotalDuration();
        const Eigen::Vector2d proj_pos = traj_.getPos(std::min(projected_time, total_dur));
        const Eigen::Vector2d cur_pos(latest_pos_ori(0), latest_pos_ori(1));
        const double deviation = (cur_pos - proj_pos).norm();
        if (deviation > replan_deviation_threshold_ &&
            (time_now - last_replan_time_).seconds() > replan_cooldown_)
        {
            force_replan_pub_->publish(std_msgs::msg::Empty());
            last_replan_time_ = time_now;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "Deviation %.3f m > %.3f m: force_replan sent, "
                                 "consider_previous=%d",
                                 deviation, replan_deviation_threshold_,
                                 replan_consider_previous_trajectory_);
            if (!replan_consider_previous_trajectory_)
            {
                replan_local_active_ = true;
            }
        }
    }

    // Check if the surrounding is crowded
    SurroundingState surrounding_state = checkSurroundingState(projected_time);

    Eigen::Matrix<double, 6, 1> mpc_init_state = predicted_state_now;
    double command_time_offset = 0.0;
    bool use_first_free_control = false;

    if (enable_delay_buffer_compensation_)
    {
        Eigen::Matrix<double, 6, 1> state_unlock = predicted_state_now;
        double lock_duration_used = 0.0;
        if (propagateStateToUnlock(predicted_state_now, time_now, state_unlock, lock_duration_used))
        {
            mpc_init_state = state_unlock;
            command_time_offset = lock_duration_used;
            use_first_free_control = true;
        }
        else
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "Delay buffer compensation unavailable, falling back to legacy delayed-index command selection");
        }
    }

    double desired_state_start_time =
        std::min(projected_time + command_time_offset, traj_.getTotalDuration());

    const bool use_local_replan = replan_local_active_ && !replan_consider_previous_trajectory_;

    Eigen::MatrixXd desired_state;
    if (use_local_replan)
    {
        const Eigen::Vector2d final_goal = traj_.getPos(traj_.getTotalDuration());
        desired_state = buildLocalReplanDesiredState(mpc_init_state.head<3>(),
                                                     mpc_init_state.tail<3>(), final_goal);
    }
    else
    {
        desired_state = buildDesiredStateMatrix(desired_state_start_time, mpc_init_state.head<3>());
    }

    // First MPC solution - this can be used for initial trajectory planning
    Eigen::MatrixXd oldPositionTrajectory, oldVelocityTrajectory, oldControlTrajectory;
    if (!executeAndPublishMpcResult(mpc_init_state.head<3>(), mpc_init_state.tail<3>(),
                                    desired_state, oldPositionTrajectory, oldVelocityTrajectory,
                                    oldControlTrajectory, surrounding_state,
                                    desired_state_start_time, false, use_first_free_control))
    {
        publishSafeZeroCommand(time_now, latest_pos_ori, surrounding_state,
                               isCrossHoleTimeActive(desired_state_start_time) ? 1 : 0);
        return;
    }

    // Rebuild the desired state matrix for the second MPC solution
    Eigen::MatrixXd rebuilt_desired_state;
    if (use_local_replan)
    {
        const Eigen::Vector2d final_goal = traj_.getPos(traj_.getTotalDuration());
        rebuilt_desired_state = buildLocalReplanDesiredState(mpc_init_state.head<3>(),
                                                             mpc_init_state.tail<3>(), final_goal);
    }
    else
    {
        rebuilt_desired_state =
            rebuildDesiredStateMatrix(desired_state_start_time, mpc_init_state.head<3>(),
                                      oldVelocityTrajectory, surrounding_state);
    }

    // Second MPC solution - this can be used for the final trajectory planning
    Eigen::MatrixXd positionTrajectory, velocityTrajectory, controlTrajectory;
    if (!executeAndPublishMpcResult(mpc_init_state.head<3>(), mpc_init_state.tail<3>(),
                                    rebuilt_desired_state, positionTrajectory, velocityTrajectory,
                                    controlTrajectory, surrounding_state, desired_state_start_time,
                                    true, use_first_free_control))
    {
        publishSafeZeroCommand(time_now, latest_pos_ori, surrounding_state,
                               isCrossHoleTimeActive(desired_state_start_time) ? 1 : 0);
        return;
    }
}

void MpcTrackingNode::visualizeReceivedTrajectory()
{
    if (traj_.getPieceNum() <= 0)
    {
        return;
    }

    // Create a marker for the trajectory using a line list.
    visualization_msgs::msg::Marker trajMarker;
    trajMarker.header.frame_id = world_frame_;
    trajMarker.header.stamp = this->now();
    trajMarker.ns = "received_trajectory";
    trajMarker.id = 0;
    trajMarker.type = visualization_msgs::msg::Marker::LINE_LIST;
    trajMarker.action = visualization_msgs::msg::Marker::ADD;
    trajMarker.color.r = 0.00;
    trajMarker.color.g = 0.50;
    trajMarker.color.b = 1.00;
    trajMarker.color.a = 1.00;
    trajMarker.scale.x = 0.30;

    // Sample the trajectory with a small timestep for a smooth visualization.
    double T = 0.01;
    Eigen::Vector2d last_point = traj_.getPos(0.0);
    for (double t = T; t < traj_.getTotalDuration(); t += T)
    {
        // Get the position at time t.
        Eigen::Vector2d current_point = traj_.getPos(t);

        // Create two points (the segment from the last point to the current point)
        geometry_msgs::msg::Point p1, p2;
        p1.x = last_point(0);
        p1.y = last_point(1);
        // p1.z = last_point(2);
        p1.z = visualization_z_m_;

        p2.x = current_point(0);
        p2.y = current_point(1);
        // p2.z = current_point(2);
        p2.z = visualization_z_m_;

        // Append the segment to the marker.
        trajMarker.points.push_back(p1);
        trajMarker.points.push_back(p2);

        last_point = current_point;
    }

    // Publish the marker so that it can be visualized (e.g., in RViz).
    received_traj_marker_pub_->publish(trajMarker);
}

void MpcTrackingNode::visualizePlannedTrajectory(Eigen::MatrixXd &positionTrajectory)
{
    // Create a marker for the trajectory using a line list.
    visualization_msgs::msg::Marker trajMarker;
    trajMarker.header.frame_id = world_frame_;
    trajMarker.header.stamp = this->now();
    trajMarker.ns = "planned_trajectory";
    trajMarker.id = 0;
    trajMarker.type = visualization_msgs::msg::Marker::LINE_LIST;
    trajMarker.action = visualization_msgs::msg::Marker::ADD;
    trajMarker.color.r = 0.00;
    trajMarker.color.g = 1.00;
    trajMarker.color.b = 0.50;
    trajMarker.color.a = 1.00;
    trajMarker.scale.x = 0.30;

    // Generate the trajectory from positionTrajectory
    for (int i = 0; i < positionTrajectory.cols() - 1; i++)
    {
        geometry_msgs::msg::Point p1, p2;
        p1.x = positionTrajectory(0, i);
        p1.y = positionTrajectory(1, i);
        p1.z = visualization_z_m_;
        p2.x = positionTrajectory(0, i + 1);
        p2.y = positionTrajectory(1, i + 1);
        p2.z = visualization_z_m_;
        trajMarker.points.push_back(p1);
        trajMarker.points.push_back(p2);
    }

    // Publish the marker so that it can be visualized (e.g., in RViz).
    planned_traj_marker_pub_->publish(trajMarker);
}

void MpcTrackingNode::visualizeMpcExpectedTrajectory(const Eigen::MatrixXd &desired_state)
{
    visualization_msgs::msg::Marker mpcExpectedMarker;
    mpcExpectedMarker.header.frame_id = world_frame_;
    mpcExpectedMarker.header.stamp = this->now();
    mpcExpectedMarker.ns = "mpc_expected_trajectory";
    mpcExpectedMarker.id = 0;
    mpcExpectedMarker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    mpcExpectedMarker.action = visualization_msgs::msg::Marker::ADD;
    // 设置颜色为紫色
    mpcExpectedMarker.color.r = 0.7;
    mpcExpectedMarker.color.g = 0.0;
    mpcExpectedMarker.color.b = 0.7;
    mpcExpectedMarker.color.a = 1.0;
    mpcExpectedMarker.scale.x = 0.2;

    // desired_state中每一行的第0和第1列为x,y坐标
    for (int i = 0; i < desired_state.rows(); i++)
    {
        geometry_msgs::msg::Point p;
        p.x = desired_state(i, 0);
        p.y = desired_state(i, 1);
        p.z = visualization_z_m_;
        mpcExpectedMarker.points.push_back(p);
    }

    mpc_expected_traj_marker_pub_->publish(mpcExpectedMarker);
}

nav_msgs::msg::Odometry
MpcTrackingNode::customDoTransform(const nav_msgs::msg::Odometry &input,
                                   const geometry_msgs::msg::TransformStamped &transform)
{
    nav_msgs::msg::Odometry output;
    output.header.stamp = input.header.stamp;
    output.header.frame_id = transform.header.frame_id;
    output.child_frame_id = input.child_frame_id;

    // Transform the pose using the provided transform.
    tf2::Transform tf_transform;
    tf2::fromMsg(transform.transform, tf_transform);
    tf2::Transform tf_pose;
    tf2::fromMsg(input.pose.pose, tf_pose);
    tf2::Transform tf_result = tf_transform * tf_pose;

    geometry_msgs::msg::Pose pose;
    pose.position.x = tf_result.getOrigin().x();
    pose.position.y = tf_result.getOrigin().y();
    pose.position.z = tf_result.getOrigin().z();
    pose.orientation.x = tf_result.getRotation().x();
    pose.orientation.y = tf_result.getRotation().y();
    pose.orientation.z = tf_result.getRotation().z();
    pose.orientation.w = tf_result.getRotation().w();
    output.pose.pose = pose;

    // child frame 保持不变，twist 由 odomCallback 用变换后的完整姿态投影到世界系。
    output.twist.twist = input.twist.twist;

    return output;
}

double MpcTrackingNode::adjustYaw(double prev_yaw, double current_yaw)
{
    while (current_yaw - prev_yaw > M_PI)
    {
        current_yaw -= 2 * M_PI;
    }
    while (current_yaw - prev_yaw < -M_PI)
    {
        current_yaw += 2 * M_PI;
    }
    return current_yaw;
}

double MpcTrackingNode::calculateProjectedTime(const Eigen::Vector3d &robot_position,
                                               double default_time)
{
    double total_duration = traj_.getTotalDuration();
    double projected_time = std::min(default_time, total_duration);

    // If reference data is available, project the robot's (x, y) onto the trajectory
    if (ref_points_.size() >= 2 && (ref_times_.size() == ref_points_.size()))
    {
        Eigen::Vector2d robot_pos(robot_position(0), robot_position(1));
        double min_vertex_dist = std::numeric_limits<double>::max();
        int nearest_index = -1;
        for (size_t i = 0; i < ref_points_.size(); i++)
        {
            double d = (robot_pos - ref_points_[i]).norm();
            if (d < min_vertex_dist)
            {
                min_vertex_dist = d;
                nearest_index = static_cast<int>(i);
            }
        }

        double best_proj_dist = std::numeric_limits<double>::max();
        double best_segment_time = projected_time; // default value

        auto try_project_segment = [&](int i)
        {
            if (i < 0 || i >= static_cast<int>(ref_points_.size()) - 1)
            {
                return;
            }
            Eigen::Vector2d A = ref_points_[i];
            Eigen::Vector2d B = ref_points_[i + 1];
            Eigen::Vector2d AB = B - A;
            double seg_len2 = AB.squaredNorm();
            if (seg_len2 > 1e-6)
            {
                double t_param = (robot_pos - A).dot(AB) / seg_len2;
                t_param = std::max(0.0, std::min(1.0, t_param));
                Eigen::Vector2d proj = A + t_param * AB;
                double dist = (robot_pos - proj).norm();
                const double candidate_time =
                    ref_times_[i] + t_param * (ref_times_[i + 1] - ref_times_[i]);
                const bool closer_in_space = dist + 1e-4 < best_proj_dist;
                const bool similar_space_but_better_time =
                    std::abs(dist - best_proj_dist) <= 1e-4 &&
                    std::abs(candidate_time - projected_time) <
                        std::abs(best_segment_time - projected_time);
                if (closer_in_space || similar_space_but_better_time)
                {
                    best_proj_dist = dist;
                    best_segment_time = candidate_time;
                }
            }
        };

        try_project_segment(nearest_index - 1);
        try_project_segment(nearest_index);

        projected_time = best_segment_time;
        double min_pro_t = fabs(robot_position.norm()) > 0.5 ? 0.0 : min_project_time_;
        projected_time = std::max(min_pro_t, std::min(projected_time, total_duration));
    }

    return projected_time;
}

void MpcTrackingNode::buildMpcTimeGrid()
{
    mpc_dt_sequence_.clear();
    mpc_cumulative_time_.clear();

    bool use_variable_grid = enable_variable_dt_;
    if (use_variable_grid &&
        (variable_dt_steps_.size() != variable_dt_values_.size() || variable_dt_steps_.empty()))
    {
        RCLCPP_WARN(this->get_logger(), "Invalid variable dt config, falling back to fixed dt");
        use_variable_grid = false;
    }

    if (use_variable_grid)
    {
        for (size_t i = 0; i < variable_dt_steps_.size(); ++i)
        {
            const int count = variable_dt_steps_[i];
            const double step_dt = variable_dt_values_[i];
            if (count <= 0 || !std::isfinite(step_dt) || step_dt <= 1e-6)
            {
                RCLCPP_WARN(this->get_logger(),
                            "Invalid variable dt segment (%d, %.6f), falling back to fixed dt",
                            count, step_dt);
                use_variable_grid = false;
                break;
            }
            for (int j = 0; j < count; ++j)
            {
                mpc_dt_sequence_.push_back(step_dt);
            }
        }

        if (use_variable_grid && static_cast<int>(mpc_dt_sequence_.size()) != max_horizon_)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "variable_dt_steps sum (%zu) must equal max_horizon (%d), falling back to fixed dt",
                mpc_dt_sequence_.size(), max_horizon_);
            use_variable_grid = false;
        }
    }

    if (!use_variable_grid)
    {
        mpc_dt_sequence_.assign(max_horizon_, dt_);
        enable_variable_dt_ = false;
        dt_ref_ = dt_;
    }

    if (!std::isfinite(dt_ref_) || dt_ref_ <= 1e-9)
    {
        dt_ref_ = dt_;
    }

    mpc_cumulative_time_.resize(max_horizon_ + 1, 0.0);
    for (int i = 0; i < max_horizon_; ++i)
    {
        mpc_cumulative_time_[i + 1] = mpc_cumulative_time_[i] + mpc_dt_sequence_[i];
    }
}

double MpcTrackingNode::getPredictionTimeOffset(int index) const
{
    if (mpc_cumulative_time_.empty())
    {
        return std::max(0, index) * dt_;
    }
    const int clamped_index =
        std::clamp(index, 0, static_cast<int>(mpc_cumulative_time_.size()) - 1);
    return mpc_cumulative_time_[clamped_index];
}

double MpcTrackingNode::getMpcStepDt(int index) const
{
    if (mpc_dt_sequence_.empty())
    {
        return dt_;
    }
    const int clamped_index = std::clamp(index, 0, static_cast<int>(mpc_dt_sequence_.size()) - 1);
    return mpc_dt_sequence_[clamped_index];
}

int MpcTrackingNode::findTimeGridIndex(double time_offset) const
{
    if (mpc_cumulative_time_.empty())
    {
        return std::min(max_horizon_, std::max(0, int(time_offset / dt_)));
    }

    const auto it = std::lower_bound(mpc_cumulative_time_.begin(), mpc_cumulative_time_.end(),
                                     std::max(0.0, time_offset));
    if (it == mpc_cumulative_time_.end())
    {
        return max_horizon_;
    }
    return static_cast<int>(std::distance(mpc_cumulative_time_.begin(), it));
}

Eigen::Vector2d MpcTrackingNode::getReferenceVelocity(double traj_time)
{
    Eigen::Vector2d vel = traj_.getVel(traj_time);
    if (isCrossHoleTimeActive(traj_time))
    {
        vel *= cross_hole_velocity_scale_;
    }
    return vel;
}

Eigen::MatrixXd MpcTrackingNode::buildDesiredStateMatrix(double projected_time,
                                                         const Eigen::Vector3d &current_position)
{
    double total_duration = traj_.getTotalDuration();
    Eigen::MatrixXd desired_state = Eigen::MatrixXd::Zero(max_horizon_, 6);

    // Determine the horizon count based on the remaining duration
    int N_horizon = std::min(max_horizon_, findTimeGridIndex(total_duration - projected_time));

    double prev_desired_yaw = current_position(2);
    bool prev_desired_yaw_init = false;

    // For each time step within the trajectory horizon,
    // use a lookahead desired point to compute the desired yaw.
    for (int i = 0; i < N_horizon; i++)
    {
        double t = projected_time + getPredictionTimeOffset(i);
        Eigen::Vector2d pos = traj_.getPos(t);
        Eigen::Vector2d vel = getReferenceVelocity(t);

        double raw_yaw = trajectoryYawToBodyYaw(vel);

        // Initialize previous desired yaw if not set.
        if (!prev_desired_yaw_init)
        {
            prev_desired_yaw = raw_yaw;
            prev_desired_yaw = adjustYaw(current_position(2), prev_desired_yaw);
            prev_desired_yaw_init = true;
        }
        // Adjust the raw yaw for continuity relative to the previous yaw.
        raw_yaw = adjustYaw(prev_desired_yaw, raw_yaw);

        // Apply a simple low-pass filter for smooth desired yaw transitions.
        double filtered_yaw =
            lowpass_yaw_alpha_ * prev_desired_yaw + (1.0 - lowpass_yaw_alpha_) * raw_yaw;

        desired_state(i, 0) = pos(0);
        desired_state(i, 1) = pos(1);
        desired_state(i, 2) = filtered_yaw; // Set the continuous and smoothed desired yaw
        desired_state(i, 3) = vel(0);
        desired_state(i, 4) = vel(1);
        desired_state(i, 5) = 0.0; // Angular velocity command (can be computed if needed)

        // Update previous desired yaw for the next horizon step.
        prev_desired_yaw = filtered_yaw;
    }

    // For extra steps beyond the available trajectory duration, repeat the final state.
    for (int i = N_horizon; i < max_horizon_; i++)
    {
        double t = total_duration;
        Eigen::Vector2d pos = traj_.getPos(t);
        Eigen::Vector2d vel = getReferenceVelocity(t);

        double speed = std::hypot(vel(0), vel(1));
        double raw_yaw = 0.0;
        if (!prev_desired_yaw_init)
        {
            prev_desired_yaw = trajectoryYawToBodyYaw(vel);
            prev_desired_yaw = adjustYaw(current_position(2), prev_desired_yaw);
            prev_desired_yaw_init = true;
        }
        if (speed > 1e-3)
        {
            raw_yaw = trajectoryYawToBodyYaw(vel);
        }
        else
        {
            raw_yaw = prev_desired_yaw;
        }
        raw_yaw = adjustYaw(prev_desired_yaw, raw_yaw);
        double filtered_yaw =
            lowpass_yaw_alpha_ * prev_desired_yaw + (1.0 - lowpass_yaw_alpha_) * raw_yaw;

        desired_state(i, 0) = pos(0);
        desired_state(i, 1) = pos(1);
        desired_state(i, 2) = filtered_yaw;
        desired_state(i, 3) = vel(0);
        desired_state(i, 4) = vel(1);
        desired_state(i, 5) = 0.0;

        prev_desired_yaw = filtered_yaw;
    }

    return desired_state;
}

Eigen::MatrixXd
MpcTrackingNode::buildLocalReplanDesiredState(const Eigen::Vector3d &current_position,
                                              const Eigen::Vector3d &current_velocity,
                                              const Eigen::Vector2d &final_goal)
{
    Eigen::MatrixXd desired_state = Eigen::MatrixXd::Zero(max_horizon_, 6);
    const Eigen::Vector2d cur_pos(current_position(0), current_position(1));
    const Eigen::Vector2d cur_vel(current_velocity(0), current_velocity(1));
    const Eigen::Vector2d to_goal = final_goal - cur_pos;
    const double total_dist = to_goal.norm();

    if (total_dist < 1e-6)
    {
        for (int i = 0; i < max_horizon_; ++i)
        {
            desired_state(i, 0) = final_goal(0);
            desired_state(i, 1) = final_goal(1);
            desired_state(i, 2) = current_position(2);
        }
        return desired_state;
    }

    const Eigen::Vector2d goal_dir = to_goal / total_dist;
    const double speed = std::max(min_lin_vel_, cur_vel.norm());
    const double total_time = total_dist / speed;

    double prev_yaw = current_position(2);
    for (int i = 0; i < max_horizon_; ++i)
    {
        const double t = getPredictionTimeOffset(i);
        const double alpha = std::min(t / std::max(total_time, 0.1), 1.0);
        const Eigen::Vector2d pos = cur_pos + to_goal * alpha;

        double vel_mag = speed;
        if (cur_vel.norm() > 1e-3 && alpha < 0.3)
        {
            const double blend = alpha / 0.3;
            vel_mag = (1.0 - blend) * cur_vel.norm() + blend * speed;
        }
        const Eigen::Vector2d vel =
            (i == 0 && cur_vel.norm() > 1e-3) ? cur_vel : goal_dir * vel_mag;

        double raw_yaw = trajectoryYawToBodyYaw(vel);
        if (i == 0)
        {
            raw_yaw = adjustYaw(current_position(2), raw_yaw);
        }
        else
        {
            raw_yaw = adjustYaw(prev_yaw, raw_yaw);
        }
        prev_yaw = raw_yaw;

        desired_state(i, 0) = pos(0);
        desired_state(i, 1) = pos(1);
        desired_state(i, 2) = raw_yaw;
        desired_state(i, 3) = vel(0);
        desired_state(i, 4) = vel(1);
        desired_state(i, 5) = 0.0;
    }
    return desired_state;
}

Eigen::MatrixXd MpcTrackingNode::rebuildDesiredStateMatrix(
    double projected_time, const Eigen::Vector3d &current_position,
    const Eigen::MatrixXd &old_planned_vel_matrix, SurroundingState surrounding_state)
{
    double total_duration = traj_.getTotalDuration();
    Eigen::MatrixXd desired_state = Eigen::MatrixXd::Zero(max_horizon_, 6);

    // Determine the horizon count based on the remaining duration
    int N_horizon = 0;

    double prev_desired_yaw = current_position(2);
    bool prev_desired_yaw_init = false;

    double t = projected_time;

    // If the surrounding area is crowded, use the closest yaw direction that parallels the reference velocity
    Eigen::Vector2d proj_vel = getReferenceVelocity(projected_time);
    double proj_yaw = trajectoryYawToBodyYaw(proj_vel);
    double yaw_error = proj_yaw - current_position(2);
    yaw_error = normalizeAngle(yaw_error); // Normalize to [-pi, pi]
    double yaw_offst = 0.0;
    if (enable_crowded_reverse_yaw_ && surrounding_state == CROWDED &&
        fabs(yaw_error) > M_PI / 2.0)
    {
        yaw_offst = M_PI;
    }

    RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                          "Yaw error: %.3f rad, offset: %.3f rad", yaw_error, yaw_offst);

    // For each time step within the trajectory horizon,
    // use a lookahead desired point to compute the desired yaw.
    while (N_horizon < max_horizon_ && t < total_duration)
    {
        Eigen::Vector2d pos = traj_.getPos(t);
        Eigen::Vector2d vel = getReferenceVelocity(t);

        double raw_yaw = trajectoryYawToBodyYaw(vel);
        raw_yaw += yaw_offst;              // Optional reverse-parallel behavior for legacy modes
        raw_yaw = normalizeAngle(raw_yaw); // Normalize to [-pi, pi]

        // Initialize previous desired yaw if not set.
        if (!prev_desired_yaw_init)
        {
            prev_desired_yaw = raw_yaw;
            prev_desired_yaw = adjustYaw(current_position(2), prev_desired_yaw);
            prev_desired_yaw_init = true;
        }
        // Adjust the raw yaw for continuity relative to the previous yaw.
        raw_yaw = adjustYaw(prev_desired_yaw, raw_yaw);

        // Apply a simple low-pass filter for smooth desired yaw transitions.
        double filtered_yaw =
            lowpass_yaw_alpha_ * prev_desired_yaw + (1.0 - lowpass_yaw_alpha_) * raw_yaw;

        desired_state(N_horizon, 0) = pos(0);
        desired_state(N_horizon, 1) = pos(1);
        desired_state(N_horizon, 2) = filtered_yaw; // Set the continuous and smoothed desired yaw
        desired_state(N_horizon, 3) = vel(0);
        desired_state(N_horizon, 4) = vel(1);
        desired_state(N_horizon, 5) = 0.0; // Angular velocity command (can be computed if needed)

        // Update previous desired yaw for the next horizon step.
        prev_desired_yaw = filtered_yaw;

        double dt = getMpcStepDt(N_horizon);
        double t_old = projected_time + getPredictionTimeOffset(N_horizon);
        if (t_old < total_duration)
        {
            Eigen::Vector2d old_ref_vel = getReferenceVelocity(t_old);
            Eigen::Vector2d old_planned_vel = old_planned_vel_matrix.col(N_horizon).head(2);
            // time factor: old_ref_vel * old_planned_vel / |old_ref_vel|^2
            const double denom = old_ref_vel.norm() * old_planned_vel.norm();
            if (denom > 1e-6)
            {
                double time_factor = old_ref_vel.dot(old_planned_vel) / denom;
                dt = std::max(0.0, time_factor * getMpcStepDt(N_horizon));
            }
        }

        t += dt;
        N_horizon += 1;
    }

    // For extra steps beyond the available trajectory duration, repeat the final state.
    for (int i = N_horizon; i < max_horizon_; i++)
    {
        double t = total_duration;
        Eigen::Vector2d pos = traj_.getPos(t);
        Eigen::Vector2d vel = getReferenceVelocity(t);

        double speed = std::hypot(vel(0), vel(1));
        double raw_yaw = 0.0;
        if (!prev_desired_yaw_init)
        {
            prev_desired_yaw = trajectoryYawToBodyYaw(vel);
            prev_desired_yaw += yaw_offst; // Optional reverse-parallel behavior for legacy modes
            prev_desired_yaw = normalizeAngle(prev_desired_yaw); // Normalize to [-pi, pi]
            prev_desired_yaw = adjustYaw(current_position(2), prev_desired_yaw);
            prev_desired_yaw_init = true;
        }
        if (speed > 1e-3)
        {
            raw_yaw = trajectoryYawToBodyYaw(vel);
            raw_yaw += yaw_offst;              // Adjust yaw based on surrounding area
            raw_yaw = normalizeAngle(raw_yaw); // Normalize to [-pi, pi]
        }
        else
        {
            raw_yaw = prev_desired_yaw;
        }
        raw_yaw = adjustYaw(prev_desired_yaw, raw_yaw);
        double filtered_yaw =
            lowpass_yaw_alpha_ * prev_desired_yaw + (1.0 - lowpass_yaw_alpha_) * raw_yaw;

        desired_state(i, 0) = pos(0);
        desired_state(i, 1) = pos(1);
        desired_state(i, 2) = filtered_yaw;
        desired_state(i, 3) = vel(0);
        desired_state(i, 4) = vel(1);
        desired_state(i, 5) = 0.0;

        prev_desired_yaw = filtered_yaw;
    }

    return desired_state;
}

Eigen::Vector3d MpcTrackingNode::predictCurrentPosition(const rclcpp::Time &time_now)
{
    // Remove timeout records
    while (!vel_buffer_.empty() && vel_buffer_.front().stamp < odom_time_)
    {
        vel_buffer_.pop_front();
    }

    // Retrieve records
    std::vector<VelocityRecord> integrationRecords;
    for (const auto &record : vel_buffer_)
    {
        if (record.stamp <= time_now)
        {
            integrationRecords.push_back(record);
        }
        else
        {
            break;
        }
    }

    // Integrate velocity
    Eigen::Vector3d integrated_offset = Eigen::Vector3d::Zero();
    if (!integrationRecords.empty())
    {
        double dt_gap = (integrationRecords.front().stamp - odom_time_).seconds();
        // First record
        integrated_offset(0) += integrationRecords.front().vx * dt_gap;
        integrated_offset(1) += integrationRecords.front().vy * dt_gap;
        integrated_offset(2) += integrationRecords.front().v_yaw * dt_gap;
        // Medium records
        for (size_t i = 0; i < integrationRecords.size() - 1; i++)
        {
            double t_i = integrationRecords[i].stamp.seconds();
            double t_next = integrationRecords[i + 1].stamp.seconds();
            double dt = t_next - t_i;
            double avg_vx = (integrationRecords[i].vx + integrationRecords[i + 1].vx) / 2.0;
            double avg_vy = (integrationRecords[i].vy + integrationRecords[i + 1].vy) / 2.0;
            double avg_vyaw = (integrationRecords[i].v_yaw + integrationRecords[i + 1].v_yaw) / 2.0;
            integrated_offset(0) += avg_vx * dt;
            integrated_offset(1) += avg_vy * dt;
            integrated_offset(2) += avg_vyaw * dt;
        }
    }

    // Predict current position with integrated offset
    Eigen::Vector3d latest_pos_ori;
    latest_pos_ori << current_state_(0) + integrated_offset(0),
        current_state_(1) + integrated_offset(1), current_state_(2) + integrated_offset(2);
    latest_pos_ori(2) = normalizeAngle(latest_pos_ori(2)); // Normalize yaw to [-pi, pi]

    return latest_pos_ori;
}

Eigen::Matrix<double, 6, 1>
MpcTrackingNode::buildCurrentPredictedState(const rclcpp::Time &time_now)
{
    Eigen::Matrix<double, 6, 1> predicted_state = Eigen::Matrix<double, 6, 1>::Zero();
    predicted_state.head<3>() = predictCurrentPosition(time_now);
    predicted_state.tail<3>() = current_state_.segment<3>(3);
    return predicted_state;
}

void MpcTrackingNode::prunePendingCommandBuffer(const rclcpp::Time &time_now)
{
    const rclcpp::Duration retention =
        rclcpp::Duration::from_seconds(std::max(0.0, delay_time_ + buffer_horizon_time_));
    const rclcpp::Time cutoff_time = time_now - retention;

    while (!pending_command_buffer_.empty() &&
           pending_command_buffer_.front().stamp_pub < cutoff_time)
    {
        pending_command_buffer_.pop_front();
    }
}

bool MpcTrackingNode::getBufferedCommandAtTime(const rclcpp::Time &query_time,
                                               Eigen::Vector3d &map_velocity,
                                               Eigen::Vector3d &map_wrench) const
{
    const rclcpp::Duration delay_duration = rclcpp::Duration::from_seconds(delay_time_);

    for (auto it = pending_command_buffer_.rbegin(); it != pending_command_buffer_.rend(); ++it)
    {
        if (it->stamp_pub + delay_duration <= query_time)
        {
            map_velocity = it->map_velocity_cmd;
            map_wrench = it->map_wrench_cmd;
            return true;
        }
    }

    map_velocity.setZero();
    map_wrench.setZero();
    return false;
}

bool MpcTrackingNode::propagateStateToUnlock(const Eigen::Matrix<double, 6, 1> &state_now,
                                             const rclcpp::Time &time_now,
                                             Eigen::Matrix<double, 6, 1> &state_unlock,
                                             double &lock_duration_used)
{
    state_unlock = state_now;
    lock_duration_used = std::max(0.0, delay_time_);
    if (lock_duration_used <= 1e-6)
    {
        return true;
    }

    const double propagation_dt = std::max(lock_propagation_dt_, timer_interval_);
    double elapsed = 0.0;
    bool used_buffered_input = false;
    Eigen::Vector3d predicted_velocity = state_unlock.tail<3>();

    while (elapsed < lock_duration_used - 1e-9)
    {
        const double dt_step = std::min(propagation_dt, lock_duration_used - elapsed);
        const rclcpp::Time query_time =
            time_now + rclcpp::Duration::from_seconds(elapsed + 0.5 * dt_step);

        Eigen::Vector3d map_velocity = Eigen::Vector3d::Zero();
        Eigen::Vector3d map_wrench = Eigen::Vector3d::Zero();
        const bool has_input = getBufferedCommandAtTime(query_time, map_velocity, map_wrench);
        if (!has_input)
        {
            if (keep_legacy_delay_steps_fallback_)
            {
                return false;
            }
            map_velocity = predicted_velocity;
        }
        else
        {
            used_buffered_input = true;
        }

        if (!map_velocity.allFinite() || !map_wrench.allFinite())
        {
            return false;
        }

        Eigen::Vector3d dynamic_velocity = predicted_velocity;
        dynamic_velocity(0) += map_wrench(0) / mass_ * dt_step;
        dynamic_velocity(1) += map_wrench(1) / mass_ * dt_step;
        dynamic_velocity(2) += map_wrench(2) / inertial_z_ * dt_step;

        Eigen::Vector3d blended_velocity = buffer_velocity_blend_ * map_velocity +
                                           (1.0 - buffer_velocity_blend_) * dynamic_velocity;

        Eigen::Vector3d avg_velocity = 0.5 * (predicted_velocity + blended_velocity);
        state_unlock(0) += avg_velocity(0) * dt_step;
        state_unlock(1) += avg_velocity(1) * dt_step;
        state_unlock(2) = normalizeAngle(state_unlock(2) + avg_velocity(2) * dt_step);
        state_unlock.tail<3>() = blended_velocity;
        predicted_velocity = blended_velocity;

        elapsed += dt_step;
    }

    if (!used_buffered_input && keep_legacy_delay_steps_fallback_)
    {
        return false;
    }

    return state_unlock.allFinite();
}

void MpcTrackingNode::appendPendingCommandRecord(const rclcpp::Time &stamp_pub,
                                                 const plan_interfaces::msg::CmdVelOri &cmd_msg,
                                                 double body_yaw, const Eigen::Vector3d &map_wrench)
{
    SentCommandRecord record;
    record.stamp_pub = stamp_pub;
    record.body_yaw = body_yaw;
    record.follow_chassis = cmd_msg.follow_chassis;
    record.cross_hole_deform = cmd_msg.cross_hole_deform;
    record.body_velocity_cmd << cmd_msg.v_x, cmd_msg.v_y, cmd_msg.v_yaw;
    record.map_velocity_cmd = g1_navigation::bodyVelocityInWorld(record.body_velocity_cmd, body_yaw);
    record.body_wrench_cmd << cmd_msg.f_x, cmd_msg.f_y, cmd_msg.tau_z;
    record.map_wrench_cmd = map_wrench;
    pending_command_buffer_.push_back(record);
}

void MpcTrackingNode::publishVelocityCandidates(const plan_interfaces::msg::CmdVelOri &cmd_msg,
                                                 double body_yaw)
{
    cmd_vel_ori_pub_->publish(cmd_msg);
    geometry_msgs::msg::TwistStamped world_candidate;
    world_candidate.header.stamp = cmd_msg.header.stamp;
    world_candidate.header.frame_id = world_frame_;
    const Eigen::Vector3d world_velocity = g1_navigation::bodyVelocityInWorld(
        {cmd_msg.v_x, cmd_msg.v_y, cmd_msg.v_yaw}, body_yaw);
    world_candidate.twist.linear.x = world_velocity.x();
    world_candidate.twist.linear.y = world_velocity.y();
    world_candidate.twist.angular.z = world_velocity.z();
    map_velocity_pub_->publish(world_candidate);
    candidate_nonzero_ = world_velocity.squaredNorm() > 1e-12;
}

void MpcTrackingNode::publishSafeZeroCommand(const rclcpp::Time &stamp,
                                             const Eigen::Vector3d &latest_pos_ori,
                                             SurroundingState surrounding_state,
                                             int cross_hole_deform)
{
    plan_interfaces::msg::CmdVelOri safe_cmd;
    safe_cmd.header.stamp = stamp;
    safe_cmd.header.frame_id = command_reference_frame_;
    safe_cmd.ori_yaw = 0.0;
    safe_cmd.v_x = 0.0;
    safe_cmd.v_y = 0.0;
    safe_cmd.v_yaw = 0.0;
    safe_cmd.f_x = 0.0;
    safe_cmd.f_y = 0.0;
    safe_cmd.tau_z = 0.0;
    safe_cmd.follow_chassis = surrounding_state == SPACIOUS ? 0 : 1;
    safe_cmd.cross_hole_deform =
        (cross_hole_deform || isCrossHolePoseActive(latest_pos_ori.head<2>())) ? 1 : 0;

    updateCrossHoleDeformCommandState(safe_cmd.cross_hole_deform, safe_cmd.header.stamp);
    publishVelocityCandidates(safe_cmd, latest_pos_ori(2));
    appendPendingCommandRecord(safe_cmd.header.stamp, safe_cmd, latest_pos_ori(2),
                               Eigen::Vector3d::Zero());
}

void MpcTrackingNode::publishCrossHoleGimbalStowHoldCommand(const rclcpp::Time &stamp,
                                                            const Eigen::Vector3d &latest_pos_ori)
{
    plan_interfaces::msg::CmdVelOri hold_cmd;
    hold_cmd.header.stamp = stamp;
    hold_cmd.header.frame_id = command_reference_frame_;
    hold_cmd.ori_yaw = 0.0;
    hold_cmd.v_x = 0.0;
    hold_cmd.v_y = 0.0;
    hold_cmd.v_yaw = 0.0;
    hold_cmd.f_x = 0.0;
    hold_cmd.f_y = 0.0;
    hold_cmd.tau_z = 0.0;
    hold_cmd.follow_chassis = 1;
    hold_cmd.cross_hole_deform = 1;

    updateCrossHoleDeformCommandState(hold_cmd.cross_hole_deform, hold_cmd.header.stamp);
    publishVelocityCandidates(hold_cmd, latest_pos_ori(2));
    appendPendingCommandRecord(hold_cmd.header.stamp, hold_cmd, latest_pos_ori(2),
                               Eigen::Vector3d::Zero());

    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                         "Holding near cross-hole until gimbal stowed, current gimbal_mode=%u",
                         static_cast<unsigned int>(latest_gimbal_mode_));
}

bool MpcTrackingNode::executeAndPublishMpcResult(
    const Eigen::Vector3d &latest_pos_ori, const Eigen::Vector3d &latest_vel,
    const Eigen::MatrixXd &desired_state, Eigen::MatrixXd &positionTrajectory,
    Eigen::MatrixXd &velocityTrajectory, Eigen::MatrixXd &controlTrajectory,
    SurroundingState surrounding_state, double desired_state_start_time, bool publish_cmd,
    bool use_first_free_control)
{
    // Create non-const copies of the vectors to pass to get_update_data
    Eigen::Vector3d pos_ori_copy = latest_pos_ori;
    Eigen::Vector3d vel_copy = latest_vel;

    // Solve the MPC problem
    update_data_t update_data = get_update_data(pos_ori_copy, vel_copy, desired_state);
    mpc_.run(update_data);

    double computation_time = mpc_.getComputationTime();
    positionTrajectory = mpc_.get_position_trajectory(); // shape: 3 * (max_horizon_ + 1)
    velocityTrajectory = mpc_.get_velocity_trajectory(); // shape: 3 * (max_horizon_ + 1)
    controlTrajectory =
        mpc_.get_control_trajectory(); // shape: 3 * (max_horizon_ + 1), [Fx, Fy, tau_z] in map frame

    const int control_index =
        use_first_free_control ? 1 : std::min(std::max(1, delay_index_), max_horizon_);
    const int desired_index =
        use_first_free_control ? 0 : std::min(std::max(0, delay_index_), max_horizon_ - 1);
    if (!desired_state.allFinite() || !positionTrajectory.allFinite() ||
        !velocityTrajectory.allFinite() || !controlTrajectory.allFinite() ||
        positionTrajectory.cols() <= control_index || velocityTrajectory.cols() <= control_index ||
        controlTrajectory.cols() <= control_index || desired_state.rows() <= desired_index)
    {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Invalid MPC output");
        return false;
    }
    const double command_traj_time =
        desired_state_start_time + getPredictionTimeOffset(control_index);
    const int cross_hole_deform = getCrossHoleDeformCommand(command_traj_time, latest_pos_ori,
                                                            positionTrajectory, control_index);

    RCLCPP_DEBUG(this->get_logger(), "MPC finished in %f ms", computation_time);
    RCLCPP_DEBUG(this->get_logger(), "Selected control index: %d, desired index: %d", control_index,
                desired_index);
    RCLCPP_DEBUG(this->get_logger(), "Velocity command: %f, %f, %f",
                velocityTrajectory(0, control_index), velocityTrajectory(1, control_index),
                velocityTrajectory(2, control_index));
    RCLCPP_DEBUG(this->get_logger(), "Force command (map): %f, %f, torque: %f",
                controlTrajectory(0, control_index), controlTrajectory(1, control_index),
                controlTrajectory(2, control_index));

    if (!publish_cmd)
    {
        return true; // Don't publish command if not requested
    }

    // Publish the predicted trajectory marker
    visualizePlannedTrajectory(positionTrajectory);
    visualizeMpcExpectedTrajectory(desired_state);

    // Publish the target pose (last point of the trajectory)
    if (positionTrajectory.cols() > 0)
    {
        geometry_msgs::msg::PoseStamped target_pose;
        target_pose.header.frame_id = world_frame_;
        target_pose.header.stamp = this->now();

        // Get the last point (column) from position trajectory
        int last_idx = positionTrajectory.cols() - 1;
        target_pose.pose.position.x = positionTrajectory(0, last_idx);
        target_pose.pose.position.y = positionTrajectory(1, last_idx);
        target_pose.pose.position.z = visualization_z_m_;

        // Set unit orientation (identity quaternion)
        target_pose.pose.orientation.x = 0.0;
        target_pose.pose.orientation.y = 0.0;
        target_pose.pose.orientation.z = 0.0;
        target_pose.pose.orientation.w = 1.0;

        target_pose_pub_->publish(target_pose);
    }

    // Check if the robot is near the final goal
    double total_duration = traj_.getTotalDuration();
    Eigen::Vector2d final_goal = traj_.getPos(total_duration);
    double distance_to_goal =
        std::hypot(latest_pos_ori(0) - final_goal(0), latest_pos_ori(1) - final_goal(1));
    if (distance_to_goal < stop_threshold_)
    {
        // Moving references use the trajectory tangent. The terminal phase uses the explicit
        // goal yaw from MincoTrajectory so the web goal orientation is honored in map frame.
        const double terminal_yaw = terminal_yaw_valid_
                                        ? terminal_yaw_
                                        : desired_state(desired_state.rows() - 1, 2);
        const double final_yaw_error = normalizeAngle(terminal_yaw - latest_pos_ori(2));
        plan_interfaces::msg::CmdVelOri stop_cmd;
        stop_cmd.header.stamp = this->now();
        stop_cmd.header.frame_id = command_reference_frame_;
        stop_cmd.ori_yaw = final_yaw_error;
        stop_cmd.v_x = 0.0;
        stop_cmd.v_y = 0.0;
        stop_cmd.v_yaw = std::clamp(final_yaw_kp_ * final_yaw_error,
                                    -final_yaw_rate_max_, final_yaw_rate_max_);
        stop_cmd.f_x = 0.0;
        stop_cmd.f_y = 0.0;
        stop_cmd.tau_z = 0.0;
        stop_cmd.follow_chassis = surrounding_state == SPACIOUS ? 0 : 1;
        stop_cmd.cross_hole_deform = cross_hole_deform;
        if (std::abs(final_yaw_error) <= final_yaw_tolerance_rad_)
        {
            stop_cmd.ori_yaw = 0.0;
            stop_cmd.v_yaw = 0.0;
        }
        updateCrossHoleDeformCommandState(stop_cmd.cross_hole_deform, stop_cmd.header.stamp,
                                          cross_hole_command_event_key_);
        publishVelocityCandidates(stop_cmd, latest_pos_ori(2));
        appendPendingCommandRecord(stop_cmd.header.stamp, stop_cmd, latest_pos_ori(2),
                                   Eigen::Vector3d::Zero());
        RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                              "At final position: yaw_error=%.3f rad, yaw_rate=%.3f rad/s",
                              final_yaw_error, stop_cmd.v_yaw);
        return true;
    }

    // 速度命令直接表达在当前 g1_base_link，ori_yaw 只保留期望航向相对当前航向的附加信息。
    plan_interfaces::msg::CmdVelOri cmd_vel_ori;
    cmd_vel_ori.header.stamp = this->now();
    cmd_vel_ori.header.frame_id = command_reference_frame_;
    cmd_vel_ori.ori_yaw = desired_state(desired_index, 2) - latest_pos_ori(2);
    cmd_vel_ori.ori_yaw = normalizeAngle(cmd_vel_ori.ori_yaw); // Normalize to [-pi, pi]
    const double body_yaw = latest_pos_ori(2);
    cmd_vel_ori.v_x = velocityTrajectory(0, control_index) * cos(body_yaw) +
                      velocityTrajectory(1, control_index) * sin(body_yaw);
    cmd_vel_ori.v_y = -velocityTrajectory(0, control_index) * sin(body_yaw) +
                      velocityTrajectory(1, control_index) * cos(body_yaw);
    cmd_vel_ori.v_yaw = velocityTrajectory(2, control_index);
    cmd_vel_ori.follow_chassis = surrounding_state == SPACIOUS ? 0 : 1;
    cmd_vel_ori.cross_hole_deform = cross_hole_deform;

    if (distance_to_goal > close_threshold_)
    {
        double disp_x = positionTrajectory(0, positionTrajectory.cols() - 1) - latest_pos_ori(0);
        double disp_y = positionTrajectory(1, positionTrajectory.cols() - 1) - latest_pos_ori(1);
        double norm_disp = sqrt(disp_x * disp_x + disp_y * disp_y);
        double v_norm = sqrt(cmd_vel_ori.v_x * cmd_vel_ori.v_x + cmd_vel_ori.v_y * cmd_vel_ori.v_y);
        if (v_norm < min_lin_vel_ && norm_disp > 1e-6)
        {
            double new_vx = disp_x / norm_disp * min_lin_vel_;
            double new_vy = disp_y / norm_disp * min_lin_vel_;
            cmd_vel_ori.v_x = new_vx * cos(body_yaw) + new_vy * sin(body_yaw);
            cmd_vel_ori.v_y = -new_vx * sin(body_yaw) + new_vy * cos(body_yaw);
        }
    }
    // Restore legacy heading-error slowdown after the minimum-speed compensation.
    if (cmd_vel_ori.follow_chassis)
    {
        const double yaw_scale =
            std::clamp(1.0 - std::abs(cmd_vel_ori.ori_yaw) / M_PI * 2.0, 0.4, 1.0);
        cmd_vel_ori.v_x *= yaw_scale;
        cmd_vel_ori.v_y *= yaw_scale;
    }

    // Transform force and torque from map frame to the current g1_base_link.
    double fx_map = controlTrajectory(0, control_index);
    double fy_map = controlTrajectory(1, control_index);
    double tau_z_map = controlTrajectory(2, control_index);

    // Rotate forces from map frame to body frame
    double fx_body = fx_map * cos(body_yaw) + fy_map * sin(body_yaw);
    double fy_body = -fx_map * sin(body_yaw) + fy_map * cos(body_yaw);
    double tau_z_body = tau_z_map; // Torque around z-axis is invariant under rotation

    // Apply force filter if enabled
    if (force_filter_enable_)
    {
        force_filter_.filterAll(fx_body, fy_body, tau_z_body, timer_interval_);
    }

    // Apply force gain to control MPC/PID weight ratio
    cmd_vel_ori.f_x = fx_body * force_gain_;
    cmd_vel_ori.f_y = fy_body * force_gain_;
    cmd_vel_ori.tau_z = tau_z_body * force_gain_;

    updateCrossHoleDeformCommandState(cmd_vel_ori.cross_hole_deform, cmd_vel_ori.header.stamp,
                                      cross_hole_command_event_key_);
    publishVelocityCandidates(cmd_vel_ori, body_yaw);

    Eigen::Vector3d buffered_map_wrench;
    buffered_map_wrench(0) = cmd_vel_ori.f_x * cos(body_yaw) - cmd_vel_ori.f_y * sin(body_yaw);
    buffered_map_wrench(1) = cmd_vel_ori.f_x * sin(body_yaw) + cmd_vel_ori.f_y * cos(body_yaw);
    buffered_map_wrench(2) = cmd_vel_ori.tau_z;
    appendPendingCommandRecord(cmd_vel_ori.header.stamp, cmd_vel_ori, body_yaw,
                               buffered_map_wrench);
    return true;
}

void MpcTrackingNode::loadCrossHoleMask()
{
    cross_hole_mask_ready_ = false;
    cross_hole_raw_mask_.release();
    cross_hole_hold_mask_.release();

    if (!cross_hole_enable_)
    {
        return;
    }

    if (cross_hole_image_path_.empty() || cross_hole_image_resolution_ <= 1e-9)
    {
        RCLCPP_WARN(this->get_logger(),
                    "Cross-hole protection enabled but image config is invalid");
        return;
    }

    const std::string resolved_path = resolvePackagePath(cross_hole_image_path_, "gcopter");
    const cv::Mat gray = cv::imread(resolved_path, cv::IMREAD_GRAYSCALE);
    if (gray.empty())
    {
        RCLCPP_WARN(this->get_logger(), "Failed to load cross-hole mask: %s",
                    resolved_path.c_str());
        return;
    }

    cv::threshold(gray, cross_hole_raw_mask_, cross_hole_black_threshold_, 255,
                  cv::THRESH_BINARY_INV);
    cross_hole_hold_mask_ = cross_hole_raw_mask_.clone();
    if (cross_hole_hold_dilate_px_ > 0)
    {
        const int k = cross_hole_hold_dilate_px_ * 2 + 1;
        const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k));
        cv::dilate(cross_hole_hold_mask_, cross_hole_hold_mask_, kernel);
    }

    cross_hole_mask_ready_ = true;
    RCLCPP_INFO(this->get_logger(), "Loaded cross-hole hold mask: %s", resolved_path.c_str());
}

int MpcTrackingNode::makeCrossHoleEventKey(double enter_time, double exit_time) const
{
    if (traj_.getPieceNum() <= 0)
    {
        return 0;
    }

    const double total_duration = traj_.getTotalDuration();
    if (total_duration <= 1e-9)
    {
        return 0;
    }

    enter_time = std::clamp(enter_time, 0.0, total_duration);
    exit_time = std::clamp(exit_time, enter_time, total_duration);
    const Eigen::Vector2d enter_pos = traj_.getPos(enter_time);
    const Eigen::Vector2d exit_pos = traj_.getPos(exit_time);
    const Eigen::Vector2d direction = exit_pos - enter_pos;

    constexpr double key_resolution = 0.2; // meters; stable under small replans/localization noise.
    const long long ex = std::llround(enter_pos.x() / key_resolution);
    const long long ey = std::llround(enter_pos.y() / key_resolution);
    const long long dir =
        direction.squaredNorm() > 1e-6
            ? std::llround(std::atan2(direction.y(), direction.x()) / (M_PI / 4.0))
            : 0;
    const long long mixed = ex * 73856093LL ^ ey * 19349663LL ^ dir * 83492791LL;
    int key = static_cast<int>(mixed & 0x7fffffff);
    return key == 0 ? 1 : key;
}

bool MpcTrackingNode::updateCrossHolePreTimeWait(double projected_time,
                                                 const Eigen::Vector3d &latest_pos_ori,
                                                 const rclcpp::Time &time_now)
{
    if (!cross_hole_enable_ || !cross_hole_pretime_wait_enable_ || cross_hole_pre_time_ <= 1e-6 ||
        cross_hole_raw_intervals_.empty())
    {
        cross_hole_pretime_wait_active_ = false;
        cross_hole_pretime_suppressed_until_clear_ = false;
        cross_hole_pretime_suppression_saw_hold_ = false;
        cross_hole_wait_event_key_ = 0;
        cross_hole_last_waited_event_key_ = 0;
        return false;
    }

    const bool in_raw_hole = isCrossHoleRawPoseActive(latest_pos_ori.head<2>());
    const bool in_hold_hole = isCrossHolePoseActive(latest_pos_ori.head<2>());
    if (cross_hole_pretime_suppressed_until_clear_)
    {
        if (in_hold_hole)
        {
            cross_hole_pretime_suppression_saw_hold_ = true;
        }
        else if (cross_hole_pretime_suppression_saw_hold_)
        {
            cross_hole_pretime_suppressed_until_clear_ = false;
            cross_hole_pretime_suppression_saw_hold_ = false;
        }
    }
    if (in_raw_hole)
    {
        cross_hole_pretime_wait_active_ = false;
        cross_hole_pretime_suppressed_until_clear_ = true;
        cross_hole_pretime_suppression_saw_hold_ = true;
        cross_hole_wait_event_key_ = 0;
        cross_hole_last_waited_event_key_ = 0;
        return false;
    }

    if (cross_hole_pretime_suppressed_until_clear_)
    {
        return false;
    }

    if (cross_hole_pretime_wait_active_)
    {
        const bool same_event_still_planned =
            std::any_of(cross_hole_raw_intervals_.begin(), cross_hole_raw_intervals_.end(),
                        [this](const CrossHoleRawInterval &interval)
                        {
                            return interval.event_key == cross_hole_wait_event_key_;
                        });
        if (!same_event_still_planned)
        {
            cross_hole_pretime_wait_active_ = false;
            cross_hole_wait_event_key_ = 0;
        }
        else if (time_now.seconds() < cross_hole_pretime_wait_until_sec_ - 1e-3)
        {
            return true;
        }
        else
        {
            cross_hole_pretime_wait_active_ = false;
            cross_hole_pretime_suppressed_until_clear_ = true;
            cross_hole_pretime_suppression_saw_hold_ = false;
            cross_hole_last_waited_event_key_ = cross_hole_wait_event_key_;
            cross_hole_wait_event_key_ = 0;
        }
    }

    const CrossHoleRawInterval *candidate = nullptr;
    double candidate_time_to_enter = std::numeric_limits<double>::infinity();
    constexpr double projection_margin = 0.05;
    for (const auto &interval : cross_hole_raw_intervals_)
    {
        if (interval.event_key == 0 || interval.exit_time + projection_margin < projected_time)
        {
            continue;
        }
        if (interval.enter_time + projection_margin < projected_time)
        {
            continue;
        }

        const double time_to_enter = std::max(0.0, interval.enter_time - projected_time);
        if (time_to_enter < candidate_time_to_enter)
        {
            candidate_time_to_enter = time_to_enter;
            candidate = &interval;
        }
    }

    if (candidate == nullptr)
    {
        cross_hole_last_waited_event_key_ = 0;
        return false;
    }

    if (candidate->event_key == cross_hole_last_waited_event_key_)
    {
        return false;
    }

    const double now_sec = time_now.seconds();
    const double pretime_already_active =
        cross_hole_deform_command_active_ && cross_hole_deform_event_key_ == candidate->event_key
            ? std::max(0.0, now_sec - cross_hole_deform_command_start_sec_)
            : 0.0;
    const double required_wait =
        cross_hole_pre_time_ - candidate_time_to_enter - pretime_already_active;
    if (required_wait <= 1e-3)
    {
        return false;
    }

    cross_hole_pretime_wait_active_ = true;
    cross_hole_wait_event_key_ = candidate->event_key;
    cross_hole_pretime_wait_until_sec_ = now_sec + required_wait;
    RCLCPP_WARN(
        this->get_logger(),
        "Cross-hole pre-time is short by %.3f s for event %d, holding position before entering",
        required_wait, cross_hole_wait_event_key_);
    return true;
}

bool MpcTrackingNode::isCrossHolePreTimeWaitActive(const rclcpp::Time &time_now)
{
    if (!cross_hole_pretime_wait_active_)
    {
        return false;
    }

    const double remaining = cross_hole_pretime_wait_until_sec_ - time_now.seconds();
    if (remaining <= 1e-3)
    {
        cross_hole_pretime_wait_active_ = false;
        cross_hole_pretime_suppressed_until_clear_ = true;
        cross_hole_pretime_suppression_saw_hold_ = false;
        if (cross_hole_wait_event_key_ != 0)
        {
            cross_hole_last_waited_event_key_ = cross_hole_wait_event_key_;
        }
        cross_hole_wait_event_key_ = 0;
        return false;
    }
    return true;
}

void MpcTrackingNode::publishCrossHolePreTimeWaitCommand(const rclcpp::Time &time_now,
                                                         const Eigen::Vector3d &latest_pos_ori)
{
    plan_interfaces::msg::CmdVelOri wait_cmd;
    wait_cmd.header.stamp = time_now;
    wait_cmd.header.frame_id = command_reference_frame_;
    wait_cmd.ori_yaw = 0.0;
    wait_cmd.v_x = 0.0;
    wait_cmd.v_y = 0.0;
    wait_cmd.v_yaw = 0.0;
    wait_cmd.f_x = 0.0;
    wait_cmd.f_y = 0.0;
    wait_cmd.tau_z = 0.0;
    wait_cmd.follow_chassis = 1;
    wait_cmd.cross_hole_deform = 1;

    updateCrossHoleDeformCommandState(wait_cmd.cross_hole_deform, wait_cmd.header.stamp,
                                      cross_hole_wait_event_key_);
    publishVelocityCandidates(wait_cmd, latest_pos_ori(2));
    appendPendingCommandRecord(wait_cmd.header.stamp, wait_cmd, latest_pos_ori(2),
                               Eigen::Vector3d::Zero());

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                         "Holding for cross-hole pre-time, remaining %.3f s",
                         std::max(0.0, cross_hole_pretime_wait_until_sec_ - time_now.seconds()));
}

void MpcTrackingNode::updateCrossHoleDeformCommandState(int cross_hole_deform,
                                                        const rclcpp::Time &stamp, int event_key)
{
    if (cross_hole_deform)
    {
        if (!cross_hole_deform_command_active_ ||
            (event_key != 0 && event_key != cross_hole_deform_event_key_))
        {
            cross_hole_deform_command_active_ = true;
            cross_hole_deform_command_start_sec_ = stamp.seconds();
            cross_hole_deform_event_key_ = event_key;
        }
    }
    else
    {
        cross_hole_deform_command_active_ = false;
        cross_hole_deform_command_start_sec_ = 0.0;
        cross_hole_deform_event_key_ = 0;
    }
}

bool MpcTrackingNode::isCrossHoleTimeActive(double traj_time)
{
    if (!cross_hole_enable_ || cross_hole_active_intervals_.empty())
    {
        return false;
    }

    if (cross_hole_stale_traj_timeout_ > 1e-6 && receive_traj_)
    {
        const double traj_age = (this->now() - traj_time_).seconds();
        if (traj_age > cross_hole_stale_traj_timeout_)
        {
            return false;
        }
    }

    for (const auto &interval : cross_hole_active_intervals_)
    {
        if (traj_time >= interval.first && traj_time <= interval.second)
        {
            return true;
        }
    }
    return false;
}

bool MpcTrackingNode::isCrossHoleRawPoseActive(const Eigen::Vector2d &pos) const
{
    if (!cross_hole_enable_ || !cross_hole_mask_ready_ || cross_hole_raw_mask_.empty() ||
        cross_hole_image_resolution_ <= 1e-9)
    {
        return false;
    }

    const int col = static_cast<int>(
        std::floor((pos.x() - cross_hole_image_origin_.x()) / cross_hole_image_resolution_ + 0.5));
    const int y_from_bottom = static_cast<int>(
        std::floor((pos.y() - cross_hole_image_origin_.y()) / cross_hole_image_resolution_ + 0.5));
    const int row = cross_hole_raw_mask_.rows - 1 - y_from_bottom;
    if (col < 0 || col >= cross_hole_raw_mask_.cols || row < 0 || row >= cross_hole_raw_mask_.rows)
    {
        return false;
    }
    return cross_hole_raw_mask_.at<unsigned char>(row, col) > 0;
}

bool MpcTrackingNode::isCrossHolePoseActive(const Eigen::Vector2d &pos) const
{
    if (!cross_hole_enable_ || !cross_hole_mask_ready_ || cross_hole_hold_mask_.empty() ||
        cross_hole_image_resolution_ <= 1e-9)
    {
        return false;
    }

    // cross_hole_image_origin_ is the center of the bottom-left pixel.
    const int col = static_cast<int>(
        std::floor((pos.x() - cross_hole_image_origin_.x()) / cross_hole_image_resolution_ + 0.5));
    const int y_from_bottom = static_cast<int>(
        std::floor((pos.y() - cross_hole_image_origin_.y()) / cross_hole_image_resolution_ + 0.5));
    const int row = cross_hole_hold_mask_.rows - 1 - y_from_bottom;
    if (col < 0 || col >= cross_hole_hold_mask_.cols || row < 0 ||
        row >= cross_hole_hold_mask_.rows)
    {
        return false;
    }
    return cross_hole_hold_mask_.at<unsigned char>(row, col) > 0;
}

bool MpcTrackingNode::shouldHoldForCrossHoleGimbalStow(double projected_time,
                                                       const Eigen::Vector3d &latest_pos_ori,
                                                       const rclcpp::Time &time_now) const
{
    if (!cross_hole_enable_ || !cross_hole_gimbal_stow_guard_enable_ ||
        cross_hole_raw_intervals_.empty() || !receive_gimbal_mode_)
    {
        return false;
    }

    if (cross_hole_gimbal_mode_timeout_ > 1e-6 &&
        (time_now - latest_gimbal_mode_time_).seconds() > cross_hole_gimbal_mode_timeout_)
    {
        return false;
    }

    if (latest_gimbal_mode_ == gimbal_mode_stowed_value_)
    {
        return false;
    }

    const Eigen::Vector2d current_pos = latest_pos_ori.head<2>();
    if (isCrossHoleRawPoseActive(current_pos) || isCrossHolePoseActive(current_pos))
    {
        return true;
    }

    constexpr double exit_margin = 0.05;
    for (const auto &interval : cross_hole_raw_intervals_)
    {
        if (interval.exit_time + exit_margin < projected_time)
        {
            continue;
        }

        const double time_to_enter = interval.enter_time - projected_time;
        if (time_to_enter <= cross_hole_gimbal_stow_guard_time_)
        {
            return true;
        }
    }

    return false;
}

int MpcTrackingNode::getCrossHoleDeformCommand(double command_traj_time,
                                               const Eigen::Vector3d &latest_pos_ori,
                                               const Eigen::MatrixXd &positionTrajectory,
                                               int control_index)
{
    cross_hole_command_event_key_ = 0;
    if (!cross_hole_enable_)
    {
        return 0;
    }

    bool pose_active = isCrossHolePoseActive(latest_pos_ori.head<2>());
    if (positionTrajectory.rows() >= 2 && control_index >= 0 &&
        control_index < positionTrajectory.cols())
    {
        pose_active =
            pose_active || isCrossHolePoseActive(positionTrajectory.col(control_index).head<2>());
    }

    const bool time_active = isCrossHoleTimeActive(command_traj_time);
    if (time_active)
    {
        for (const auto &interval : cross_hole_raw_intervals_)
        {
            const double active_start = std::max(0.0, interval.enter_time - cross_hole_pre_time_);
            const double active_end = interval.exit_time;
            if (command_traj_time >= active_start - 1e-6 && command_traj_time <= active_end + 1e-6)
            {
                cross_hole_command_event_key_ = interval.event_key;
                break;
            }
        }
    }

    return (time_active || pose_active) ? 1 : 0;
}

SurroundingState MpcTrackingNode::checkSurroundingState(double projected_time)
{
    if (ref_times_.size() < 2)
    {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Surrounding area: TRANSITION by missing spacious data");
        return TRANSITION;
    }
    if (traj_is_spacious_.empty())
    {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Surrounding area: SPACIOUS by empty via points");
        return SPACIOUS;
    }

    for (size_t i = 0; i < ref_times_.size() - 1; ++i)
    {
        if (projected_time >= ref_times_[i] && projected_time <= ref_times_[i + 1])
        {
            const int prev_via = static_cast<int>(i) - 1;
            const int next_via = static_cast<int>(i);

            const bool prev_crowded = prev_via >= 0 &&
                                      prev_via < static_cast<int>(traj_is_spacious_.size()) &&
                                      !traj_is_spacious_[prev_via];
            const bool next_crowded = next_via >= 0 &&
                                      next_via < static_cast<int>(traj_is_spacious_.size()) &&
                                      !traj_is_spacious_[next_via];
            if (prev_crowded || next_crowded)
            {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                     "Surrounding area: CROWDED");
                return CROWDED;
            }

            int j = next_via + 1;
            const int j_end =
                std::min(static_cast<int>(traj_is_spacious_.size()) - 1, next_via + 2);
            while (j <= j_end)
            {
                if (!traj_is_spacious_[j])
                {
                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                         "Surrounding area: TRANSITION");
                    return TRANSITION;
                }
                j++;
            }
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "Surrounding area: SPACIOUS");
            return SPACIOUS;
        }
    }
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Surrounding area: TRANSITION by default");
    return TRANSITION; // Default to transition if not found
}

// 初始化 ROS 2，创建跟踪节点并处理订阅与控制定时器，退出后释放 ROS 资源。
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MpcTrackingNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
