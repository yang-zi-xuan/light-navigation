// MpcTrackingNode 的声明。
// 节点订阅 gcopter 发布的 MINCO 轨迹和里程计，以 controller.timer_interval 为周期做两次 MPC
// 求解，发布 plan_interfaces/CmdVelOri 与 map 系 TwistStamped 观察候选。
// 另含狗洞区域的伸缩标志与原地等待逻辑、命令延迟补偿，以及偏离轨迹时的 /force_replan 触发。
// 坐标系约定: 状态与轨迹在 world frame；CmdVelOri 速度位于当前机体坐标系，角度单位 rad。
#pragma once

#include <memory>
#include <vector>
#include <deque>
#include <chrono>
#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "tf2/utils.h"
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/LinearMath/Transform.h>
// Foxy ships .h; newer ROS releases expose the same conversion API as .hpp.
#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif

#include "gcopter/minco.hpp"
#include "gcopter/trajectory.hpp"
#include "gcopter/traj_representation.hpp"
#include "plan_interfaces/msg/minco_trajectory.hpp"
#include "plan_interfaces/msg/cmd_vel_ori.hpp"
#include "mpc/mpc_interface.h"
#include "mpc_tracking/force_filter.hpp"
#include "mpc_tracking/planar_velocity.hpp"

// 一条里程计速度记录，用于按时间戳积分。速度在 map 系。
struct VelocityRecord
{
    rclcpp::Time stamp; // 里程计 header 时间戳
    double vx;          // m/s
    double vy;          // m/s
    double v_yaw;       // rad/s
};

// 一条已发布的命令记录，用于延迟补偿时回查 "命令发出后尚未生效" 的输入。
struct SentCommandRecord
{
    rclcpp::Time stamp_pub; // 命令发布时间
    double body_yaw{0.0};   // 发布命令时机体在 map 系下的航向 (rad)，用于机体系与 map 系互转
    int follow_chassis{0};
    int cross_hole_deform{0};
    Eigen::Vector3d body_velocity_cmd{Eigen::Vector3d::Zero()}; // 机体系 [v_x, v_y, v_yaw]
    Eigen::Vector3d map_velocity_cmd{Eigen::Vector3d::Zero()};  // map 系 [v_x, v_y, v_yaw]
    Eigen::Vector3d body_wrench_cmd{Eigen::Vector3d::Zero()};   // 机体系 [f_x, f_y, tau_z]
    Eigen::Vector3d map_wrench_cmd{Eigen::Vector3d::Zero()};    // map 系 [F_x, F_y, tau_z]
};

// 轨迹与狗洞区域相交的一段原始时间区间，由 MincoTrajectory 的 enter/exit 时间生成。
struct CrossHoleRawInterval
{
    double enter_time{0.0}; // 进入狗洞区域的轨迹时间 (s)，相对本条轨迹起点
    double exit_time{0.0};  // 离开狗洞区域的轨迹时间 (s)，相对本条轨迹起点
    int event_key{0};       // 事件标识，由进入点位置与穿越方向哈希得到，0 表示无效
};

// 轨迹当前所处区域的拥挤程度，来自 MincoTrajectory.is_point_spacious，影响 follow_chassis 标志
enum SurroundingState
{
    SPACIOUS,
    CROWDED,
    TRANSITION
};

class MpcTrackingNode : public rclcpp::Node
{
  public:
    // 读取参数，创建发布器、订阅器和控制定时器，初始化 MPC 与力滤波器。
    explicit MpcTrackingNode();

  private:
    // 订阅: 里程计、速度、MINCO 轨迹；G1 配置关闭 gimbal_mode 的业务逻辑。
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr vel_sub_;
    rclcpp::Subscription<plan_interfaces::msg::MincoTrajectory>::SharedPtr minco_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr gimbal_mode_sub_;
    std::string odom_topic_;
    std::string vel_topic_;
    std::string minco_traj_topic_;
    std::string gimbal_mode_topic_;
    std::string world_frame_;
    std::string body_frame_;
    std::string command_reference_frame_;
    double odom_timeout_s_;
    double visualization_z_m_;
    std::chrono::steady_clock::time_point odom_received_at_;

    // tf2: 查询输入 pose frame 到 world_frame_ 的变换。
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    // 发布: 命令、预测路径 (已创建但没有发布数据)、三个 RViz 轨迹 Marker、
    // MPC 预测终点位姿、重规划请求 (std_msgs/Empty，话题 /force_replan)
    rclcpp::Publisher<plan_interfaces::msg::CmdVelOri>::SharedPtr cmd_vel_ori_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr map_velocity_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr predict_path_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr received_traj_marker_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr planned_traj_marker_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr mpc_expected_traj_marker_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr force_replan_pub_;
    std::string cmd_vel_ori_topic_;
    std::string predict_path_topic_;
    std::string received_traj_marker_topic_;
    std::string planned_traj_marker_topic_;
    std::string mpc_expected_traj_marker_topic_;
    std::string target_pose_topic_;

    // 控制定时器，周期为 controller.timer_interval，回调为 controlLoop()
    rclcpp::TimerBase::SharedPtr control_timer_;

    // MPC 建模与求解
    MPC_interface mpc_;

    // 当前轨迹: minco_ 为参数化对象，traj_ 为其生成的 2 维 5 次分段轨迹 (时间从轨迹起点计)
    minco::MINCO_S3NU minco_;
    Trajectory<5, 2> traj_;
    // 参考折线: 起点、途经点、终点的 (x, y)，以及对应的累积时间 (s)，用于计算投影时间
    vector<Eigen::Vector2d> ref_points_;
    vector<double> ref_times_;
    // 每个途经点周围是否开阔，1 为开阔，0 为拥挤，长度为分段数减 1
    vector<int32_t> traj_is_spacious_;
    // 狗洞伸缩标志的生效时间区间 [start, end] (s)，相对轨迹起点，按 start 升序
    std::vector<std::pair<double, double>> cross_hole_active_intervals_;

    // 状态: 是否已收到轨迹、里程计、速度消息
    bool receive_traj_{false};
    bool receive_odom_{false};
    bool receive_vel_{false};
    bool candidate_nonzero_{false}; // 仅用于输入失效时发布一次零候选
    double terminal_yaw_{0.0}; // 目标终端航向，map 坐标系，单位 rad
    bool terminal_yaw_valid_{false};
    double traj_duration_{0.0}; // 当前未被使用
    // traj_time_ 为当前轨迹消息的 header 时间，作为轨迹时间 0 点；odom_time_ 为最新里程计时间戳
    rclcpp::Time traj_time_;
    rclcpp::Time odom_time_;
    // 最新里程计状态 (map 系): x, y, yaw, v_x, v_y, v_yaw
    Eigen::VectorXd current_state_{Eigen::VectorXd::Zero(6)};
    // 里程计速度记录和已发布命令记录，后者按发布时间升序
    std::deque<VelocityRecord> vel_buffer_;
    std::deque<SentCommandRecord> pending_command_buffer_;

    // MPC 参数，对应 mpc.* 参数
    int max_horizon_;         // 预测步数
    double dt_;               // 固定预测步长 (s)
    double inertial_z_;       // 绕 z 轴转动惯量 (kg*m^2)
    double mass_;             // 质量 (kg)
    double max_force_;        // 单轴力限幅 (N)
    double max_torque_;       // 力矩限幅 (N*m)
    bool enable_variable_dt_; // 是否使用变步长预测网格，网格配置无效时被置为 false
    double dt_ref_;           // 代价缩放参考步长 (s)
    std::vector<int> variable_dt_steps_;
    std::vector<double> variable_dt_values_;
    // 预测网格: 逐步步长 (s) 和累积时间 (s)，累积时间长度为 max_horizon_ + 1，首项为 0
    std::vector<double> mpc_dt_sequence_;
    std::vector<double> mpc_cumulative_time_;

    // 控制器参数，对应 controller.* 参数
    double timer_interval_;    // 控制周期 (s)
    double delay_time_;        // 控制链路延迟 (s)
    int delay_index_;          // delay_time_ 在预测网格上对应的步序号
    double lowpass_yaw_alpha_; // 期望航向低通系数，0 表示不滤波，1 表示保持上一步航向
    double stop_threshold_;    // 到终点距离小于该值 (m) 时发布零命令
    double close_threshold_;   // 到终点距离小于该值 (m) 时关闭最小速度补偿
    double min_project_time_;  // 投影时间下限 (s)
    double min_lin_vel_;       // 最小线速度 (m/s)
    bool enable_crowded_reverse_yaw_; // 拥挤区域是否允许将切线航向翻转 pi
    double final_yaw_tolerance_rad_; // 到点后允许的终端航向误差 (rad)
    double final_yaw_kp_;            // 到点原地转向比例增益 ((rad/s)/rad)
    double final_yaw_rate_max_;      // 到点原地转向角速度上限 (rad/s)
    bool enable_delay_buffer_compensation_; // 是否按命令历史前推状态做延迟补偿

    // 重规划参数，对应 replan.* 参数
    double replan_deviation_threshold_; // 偏离阈值 (m)，不大于 0 时关闭检查
    double replan_cooldown_;            // 两次触发的最小间隔 (s)
    bool replan_consider_previous_trajectory_;
    rclcpp::Time last_replan_time_;     // 上一次触发时间，初值为节点启动时刻
    bool replan_local_active_{false};   // 为 true 时使用直连终点的本地参考，收到新轨迹后清除
    double buffer_horizon_time_;   // 命令历史在 delay_time_ 之外多保留的时长 (s)
    double lock_propagation_dt_;   // 状态前推的积分步长 (s)
    double buffer_velocity_blend_; // 前推时已发布速度命令的融合比例，范围 0 到 1
    bool keep_legacy_delay_steps_fallback_; // 命令历史覆盖不足时回退到按 delay_index_ 取命令

    // 狗洞参数，对应 controller.cross_hole.* 参数，长度单位 m，时间单位 s
    bool cross_hole_enable_;
    std::string cross_hole_image_path_;
    Eigen::Vector2d cross_hole_image_origin_{-14.1, -7.6}; // 图片左下角像素中心的 map 系坐标
    double cross_hole_image_resolution_{0.05};             // m/pixel
    int cross_hole_black_threshold_{128};
    int cross_hole_hold_dilate_px_{4};
    double cross_hole_stale_traj_timeout_{0.35};
    bool cross_hole_pretime_wait_enable_{true};
    double cross_hole_pre_time_{1.0};
    double cross_hole_velocity_scale_{1.0};
    // gimbal_mode 守卫的参数与最近一条 gimbal_mode 消息
    bool cross_hole_gimbal_stow_guard_enable_{true};
    double cross_hole_gimbal_stow_guard_time_{0.35};
    double cross_hole_gimbal_mode_timeout_{0.2};
    uint8_t gimbal_mode_stowed_value_{3};
    uint8_t latest_gimbal_mode_{0};
    bool receive_gimbal_mode_{false};
    rclcpp::Time latest_gimbal_mode_time_;
    // mask 图: raw 为狗洞区域，hold 为膨胀后的保持区域，像素值 255 表示区域内
    cv::Mat cross_hole_raw_mask_;
    cv::Mat cross_hole_hold_mask_;
    bool cross_hole_mask_ready_{false};
    // 当前轨迹与狗洞区域相交的原始区间，按进入时间升序
    std::vector<CrossHoleRawInterval> cross_hole_raw_intervals_;
    // pre_time 原地等待的状态: 是否正在等待、是否在机器人离开狗洞前抑制再次等待、
    // 抑制期间是否见过保持区域、等待结束的时刻 (s，节点时钟)
    bool cross_hole_pretime_wait_active_{false};
    bool cross_hole_pretime_suppressed_until_clear_{false};
    bool cross_hole_pretime_suppression_saw_hold_{false};
    double cross_hole_pretime_wait_until_sec_{0.0};
    // 事件标识: 正在等待的事件、最近一次等待过的事件、当前伸缩命令对应的事件、
    // 本次 MPC 命令对应的事件
    int cross_hole_wait_event_key_{0};
    int cross_hole_last_waited_event_key_{0};
    int cross_hole_deform_event_key_{0};
    int cross_hole_command_event_key_{0};
    // 已发布命令中的伸缩标志是否处于置位状态，以及本次置位的起始时刻 (s，节点时钟)
    bool cross_hole_deform_command_active_{false};
    double cross_hole_deform_command_start_sec_{0.0};

    // 力前馈滤波
    bool force_filter_enable_;      // 是否启用滤波
    double force_gain_;             // 力前馈增益，发布的 f_x、f_y、tau_z 均乘以该值
    ForceFilterGroup force_filter_; // f_x、f_y、tau_z 三通道滤波器组

    // 回调
    // 里程计回调: 变换到 map 系，更新 current_state_，追加速度记录
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    // 速度回调: 只在已收到里程计后记录 receive_vel_
    void velCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
    // 轨迹回调: 校验并更新 MINCO 轨迹、狗洞区间和参考折线
    void mincoCallback(const plan_interfaces::msg::MincoTrajectory::SharedPtr msg);
    // gimbal_mode 回调: 记录最新取值和接收时间
    void gimbalModeCallback(const std_msgs::msg::UInt8::SharedPtr msg);
    // 控制定时器回调: 一次完整的控制周期
    void controlLoop();
    // 发布接收到的轨迹 Marker (蓝色)
    void visualizeReceivedTrajectory();
    // 发布 MPC 预测位置轨迹 Marker (绿色)
    void visualizePlannedTrajectory(Eigen::MatrixXd &positionTrajectory);
    // 发布 MPC 参考轨迹 Marker (紫色)，desired_state 每行为一步，前两列为 x、y
    void visualizeMpcExpectedTrajectory(const Eigen::MatrixXd &desired_state);
    // 把里程计位姿变换到 transform 的目标系，twist 原样拷贝，由调用方按 child_frame_id 处理
    nav_msgs::msg::Odometry
    customDoTransform(const nav_msgs::msg::Odometry &input,
                      const geometry_msgs::msg::TransformStamped &transform);

    // 工具方法
    // 使 current_yaw 与 prev_yaw 相差不超过 pi，保证航向序列连续
    double adjustYaw(double prev_yaw, double current_yaw);
    // 把机器人位置投影到参考折线，得到对应的轨迹时间 (s)，default_time 为投影不可用时的取值
    double calculateProjectedTime(const Eigen::Vector3d &robot_position, double default_time);
    // 按参数生成预测网格 mpc_dt_sequence_ 与 mpc_cumulative_time_
    void buildMpcTimeGrid();
    // 预测网格第 index 步起点相对第 0 步的时间偏移 (s)，index 超出范围时取边界
    double getPredictionTimeOffset(int index) const;
    // 预测网格第 index 步的步长 (s)，index 超出范围时取边界
    double getMpcStepDt(int index) const;
    // 返回累积时间不小于 time_offset 的最小网格序号，超出网格时返回 max_horizon_
    int findTimeGridIndex(double time_offset) const;
    // 第一次求解的参考: 从 projected_time 起按预测网格逐步取轨迹位置与速度，航向取速度方向
    Eigen::MatrixXd buildDesiredStateMatrix(double projected_time,
                                            const Eigen::Vector3d &current_position);
    // 重规划期间的本地参考: 从当前位置到 final_goal 的匀速直线，航向取行进方向
    Eigen::MatrixXd buildLocalReplanDesiredState(const Eigen::Vector3d &current_position,
                                                 const Eigen::Vector3d &current_velocity,
                                                 const Eigen::Vector2d &final_goal);
    // 求解一次 MPC 并校验输出。publish_cmd 为 true 时还发布可视化、目标位姿和命令。
    // use_first_free_control 为 true 时取第 1 步控制，否则取 delay_index_ 对应步。
    // 返回 false 表示 MPC 输出非法，调用方应发布安全零命令。
    bool executeAndPublishMpcResult(
        const Eigen::Vector3d &latest_pos_ori, const Eigen::Vector3d &latest_vel,
        const Eigen::MatrixXd &desired_state, Eigen::MatrixXd &positionTrajectory,
        Eigen::MatrixXd &velocityTrajectory, Eigen::MatrixXd &controlTrajectory,
        SurroundingState surrounding_state, double desired_state_start_time,
        bool publish_cmd = true, bool use_first_free_control = false);

    // 第二次求解的参考: 用第一次求解得到的速度修正各步时间推进量，拥挤区域按需反向航向
    Eigen::MatrixXd rebuildDesiredStateMatrix(double projected_time,
                                              const Eigen::Vector3d &current_position,
                                              const Eigen::MatrixXd &old_planned_vel_matrix,
                                              SurroundingState surrounding_state);

    // 状态预测与延迟补偿
    // 返回 time_now 时刻的预测位姿 [x, y, yaw]
    Eigen::Vector3d predictCurrentPosition(const rclcpp::Time &time_now);
    // 返回 [x, y, yaw, v_x, v_y, v_yaw]，位姿为预测值，速度取最新里程计
    Eigen::Matrix<double, 6, 1> buildCurrentPredictedState(const rclcpp::Time &time_now);
    // 丢弃早于 delay_time_ + buffer_horizon_time_ 的已发布命令记录
    void prunePendingCommandBuffer(const rclcpp::Time &time_now);
    // 查找在 query_time 时已经生效的最新命令 (发布时间加 delay_time_ 不晚于 query_time)，
    // 找到返回 true，否则输出置零并返回 false
    bool getBufferedCommandAtTime(const rclcpp::Time &query_time, Eigen::Vector3d &map_velocity,
                                  Eigen::Vector3d &map_wrench) const;
    // 把 state_now 沿命令历史前推 delay_time_，得到命令真正生效时的状态 state_unlock，
    // lock_duration_used 输出实际前推时长。前推不可用时返回 false
    bool propagateStateToUnlock(const Eigen::Matrix<double, 6, 1> &state_now,
                                const rclcpp::Time &time_now,
                                Eigen::Matrix<double, 6, 1> &state_unlock,
                                double &lock_duration_used);
    // 把一条已发布命令转换为 SentCommandRecord 并存入 pending_command_buffer_
    void appendPendingCommandRecord(const rclcpp::Time &stamp_pub,
                                    const plan_interfaces::msg::CmdVelOri &cmd_msg, double body_yaw,
                                    const Eigen::Vector3d &map_wrench);
    // 同时发布当前机体和 map 两种观察候选，独立于命令历史补偿开关。
    void publishVelocityCandidates(const plan_interfaces::msg::CmdVelOri &cmd_msg,
                                    double body_yaw);
    // 发布全零速度与力的安全命令
    void publishSafeZeroCommand(const rclcpp::Time &stamp, const Eigen::Vector3d &latest_pos_ori,
                                SurroundingState surrounding_state, int cross_hole_deform);
    // gimbal_mode 守卫触发时发布原地保持命令 (零速度零力，伸缩标志置 1)
    void publishCrossHoleGimbalStowHoldCommand(const rclcpp::Time &stamp,
                                               const Eigen::Vector3d &latest_pos_ori);

    // 判断 projected_time 附近轨迹的拥挤程度
    SurroundingState checkSurroundingState(double projected_time);
    // 由进入点位置 (0.2 m 量化) 与穿越方向 (45 度量化) 生成稳定的事件标识，无效时返回 0
    int makeCrossHoleEventKey(double enter_time, double exit_time) const;
    // 更新 pre_time 原地等待状态机，返回本周期是否需要等待
    bool updateCrossHolePreTimeWait(double projected_time, const Eigen::Vector3d &latest_pos_ori,
                                    const rclcpp::Time &time_now);
    // 查询并更新等待是否仍在进行，到期时结束等待
    bool isCrossHolePreTimeWaitActive(const rclcpp::Time &time_now);
    // 发布 pre_time 等待期间的原地保持命令 (零速度零力，伸缩标志置 1)
    void publishCrossHolePreTimeWaitCommand(const rclcpp::Time &time_now,
                                            const Eigen::Vector3d &latest_pos_ori);
    // 根据本次命令的伸缩标志更新 "伸缩命令是否生效、起始时刻、事件标识" 三项记录
    void updateCrossHoleDeformCommandState(int cross_hole_deform, const rclcpp::Time &stamp,
                                           int event_key = 0);
    // 读取 mask 图，生成 raw 与 hold 两张掩码
    void loadCrossHoleMask();
    // 轨迹时间 traj_time 是否位于狗洞生效区间内 (轨迹已过期时为 false)
    bool isCrossHoleTimeActive(double traj_time);
    // 轨迹速度，狗洞生效区间内乘以 cross_hole_velocity_scale_
    Eigen::Vector2d getReferenceVelocity(double traj_time);
    // map 系位置 pos 是否落在狗洞原始区域内
    bool isCrossHoleRawPoseActive(const Eigen::Vector2d &pos) const;
    // map 系位置 pos 是否落在膨胀后的保持区域内
    bool isCrossHolePoseActive(const Eigen::Vector2d &pos) const;
    // gimbal_mode 守卫是否要求原地保持
    bool shouldHoldForCrossHoleGimbalStow(double projected_time,
                                          const Eigen::Vector3d &latest_pos_ori,
                                          const rclcpp::Time &time_now) const;
    // 计算本次命令的伸缩标志 (1 或 0)，同时记录对应的事件标识到 cross_hole_command_event_key_
    int getCrossHoleDeformCommand(double command_traj_time, const Eigen::Vector3d &latest_pos_ori,
                                  const Eigen::MatrixXd &positionTrajectory, int control_index);
};
