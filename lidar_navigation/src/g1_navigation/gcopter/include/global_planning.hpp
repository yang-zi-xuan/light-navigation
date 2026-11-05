#ifndef GLOBAL_PLANNING_HPP
#define GLOBAL_PLANNING_HPP

#include "misc/visualizer.hpp"
#include "gcopter/trajectory.hpp"
#include "gcopter/gcopter.hpp"
#include "gcopter/sdf_map.hpp"
#include "gcopter/jps_search.hpp"
#include "gcopter/endpoint_optimizer.hpp"
#include "gcopter/cross_hole_checker.hpp"
#include "gcopter/directional_access_map.hpp"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/empty.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "plan_interfaces/msg/minco_trajectory.hpp"
#include "plan_interfaces/msg/navigation_goal.hpp"
#include "plan_interfaces/msg/navigation_control.hpp"
#include "plan_interfaces/msg/navigation_event.hpp"
#include <mutex>
#include "plan_interfaces/navigation_identity.hpp"
#include "plan_interfaces/srv/preview_navigation_segment.hpp"
#include <std_msgs/msg/int32_multi_array.hpp>

#include <tf2/LinearMath/Quaternion.h>
#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif

#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>
#include <tbb/global_control.h>

struct Config
{
    // 参数
    std::string mapTopic;
    std::string targetTopic;
    std::string odomTopic;
    double voxelWidth;
    double maxVelMag;
    double maxAccMag;
    double safeDisMag;
    double spaciousSafeDis;
    double speedEps;
    double weightT;
    std::vector<double> chiVec;
    double smoothingEps;
    int integralIntervs;
    double jps_safe_dis;
    double endpoint_optimize_max_distance;
    int endpoint_optimize_max_expanded_cells;
    bool is_omni;
    double kino_jps_cut_traj_length;
    double kino_jps_sample_time;
    double kino_jps_yaw_weight;
    double kino_jps_distance_weight;
    double kino_jps_max_vel;
    double kino_jps_max_acc;
    int lbfgs_mem_size;
    int lbfgs_past;
    double lbfgs_min_step;
    double lbfgs_g_epsilon;
    double lbfgs_delta;
    int lbfgs_max_linesearch;
    int lbfgs_max_iterations;

    bool is_plan_from_ego_pose;
    bool publish_trajectory_odom;
    int replan_ego_pose_backward_steps;
    double replan_wpt_safeDis;
    double replan_velocity_threshold; // 速度阈值，从高于此值变为低于时触发局部重规划
    bool replan_use_prev_traj; // TOTAL_REPLAN 时是否使用上一轨迹信息构造初速度
    CrossHoleCheckerConfig cross_hole;
    DirectionalAccessMapConfig directional_access;

    Config(const rclcpp::Node::SharedPtr &node)
    {
        // Declare default parameter values
        node->declare_parameter("gcopter.MapTopic", std::string("/voxel_map"));
        node->declare_parameter("gcopter.TargetTopic", std::string("/goal_pose"));
        node->declare_parameter("gcopter.OdomTopic", std::string("/odom"));
        node->declare_parameter("gcopter.is_plan_from_ego_pose", false);
        node->declare_parameter("gcopter.PublishTrajectoryOdom", false);
        node->declare_parameter("gcopter.Replan.ego_pose_backward_steps", 0);
        node->declare_parameter("gcopter.Replan.wpt_safeDis", 0.3);
        node->declare_parameter("gcopter.Replan.velocity_threshold", 0.2); // 默认速度阈值
        node->declare_parameter("gcopter.Replan.use_prev_traj", true); // 默认开启上一轨迹初速度
        node->declare_parameter("gcopter.CrossHole.Enable", true);
        node->declare_parameter("gcopter.CrossHole.ImagePath",
                                std::string("config/cross_hole.png"));
        node->declare_parameter("gcopter.CrossHole.ImageOrigin", std::vector<double>{-14.1, -7.6});
        node->declare_parameter("gcopter.CrossHole.ImageResolution", 0.05);
        node->declare_parameter("gcopter.CrossHole.BlackThreshold", 128);
        node->declare_parameter("gcopter.CrossHole.MorphClosePx", 1);
        node->declare_parameter("gcopter.CrossHole.RemoveComponentAreaPx", 3);
        node->declare_parameter("gcopter.CrossHole.DetectDilatePx", 1);
        node->declare_parameter("gcopter.CrossHole.SampleDt", 0.01);
        node->declare_parameter("gcopter.CrossHole.MinCrossBlackPixels", 4);
        node->declare_parameter("gcopter.CrossHole.MinCrossLength", 0.15);
        node->declare_parameter("gcopter.CrossHole.MinCrossDuration", 0.03);
        node->declare_parameter("gcopter.CrossHole.MaxWhiteGapPixels", 1);
        node->declare_parameter("gcopter.CrossHole.MaxWhiteGapTime", 0.03);
        node->declare_parameter("gcopter.CrossHole.MergeGapTime", 0.15);
        node->declare_parameter("gcopter.CrossHole.PreTime", 0.6);
        node->declare_parameter("gcopter.CrossHole.PostTime", 0.4);
        node->declare_parameter("gcopter.DirectionalAccess.Enable", false);
        node->declare_parameter("gcopter.DirectionalAccess.BlockUpImagePath", std::string(""));
        node->declare_parameter("gcopter.DirectionalAccess.BlockDownImagePath", std::string(""));
        node->declare_parameter("gcopter.DirectionalAccess.BlockLeftImagePath", std::string(""));
        node->declare_parameter("gcopter.DirectionalAccess.BlockRightImagePath", std::string(""));
        node->declare_parameter("gcopter.DirectionalAccess.ImageOrigin",
                                std::vector<double>{-14.1, -7.6});
        node->declare_parameter("gcopter.DirectionalAccess.ImageResolution", 0.05);
        node->declare_parameter("gcopter.DirectionalAccess.BlackThreshold", 128);
        node->declare_parameter("gcopter.DirectionalAccess.MorphClosePx", 0);
        node->declare_parameter("gcopter.DirectionalAccess.DetectDilatePx", 0);
        node->declare_parameter("gcopter.DirectionalAccess.ApplyToBothCells", true);
        node->declare_parameter("gcopter.DirectionalAccess.StrictDiagonal", true);
        node->declare_parameter("gcopter.VoxelWidth", 0.10);
        node->declare_parameter("gcopter.MaxVelMag", 4.0);
        node->declare_parameter("gcopter.MaxAccMag", 4.0);
        node->declare_parameter("gcopter.SafeDisMag", 0.5);
        node->declare_parameter("gcopter.SpaciousSafeDis", 0.5);
        node->declare_parameter("gcopter.SpeedEps", 0.0001);
        node->declare_parameter("gcopter.WeightT", 2.0);
        node->declare_parameter("gcopter.ChiVec",
                                std::vector<double>{5.0e+5, 5.0e+5, 1.0e+2, 1.0e+2, 1.0e+3});
        node->declare_parameter("gcopter.SmoothingEps", 5e-2);
        node->declare_parameter("gcopter.IntegralIntervs", 8);
        node->declare_parameter("gcopter.JPS_SafeDis", 0.25);
        node->declare_parameter("gcopter.EndpointOptimize.MaxDistance", 0.4);
        node->declare_parameter("gcopter.EndpointOptimize.MaxExpandedCells", 2048);
        node->declare_parameter("gcopter.is_omni", false);
        node->declare_parameter("gcopter.Kino_JPS.Cut_Traj_Length", 1000.0);
        node->declare_parameter("gcopter.Kino_JPS.Sample_Time", 0.10);
        node->declare_parameter("gcopter.Kino_JPS.Yaw_Weight", 0.3);
        node->declare_parameter("gcopter.Kino_JPS.Distance_Weight", 1.0);
        node->declare_parameter("gcopter.Kino_JPS.Max_Vel", 3.0);
        node->declare_parameter("gcopter.Kino_JPS.Max_Acc", 3.0);
        node->declare_parameter("gcopter.Lbfgs.Mem_Size", 128);
        node->declare_parameter("gcopter.Lbfgs.Past", 2);
        node->declare_parameter("gcopter.Lbfgs.Min_Step", 1.0e-32);
        node->declare_parameter("gcopter.Lbfgs.G_Epsilon", 0.0);
        node->declare_parameter("gcopter.Lbfgs.Delta", 5.0e-5);
        node->declare_parameter("gcopter.Lbfgs.Max_LineSearch", 32);
        node->declare_parameter("gcopter.Lbfgs.Max_Iterations", 500);

        // 读取参数并进行类型转换
        mapTopic = node->get_parameter("gcopter.MapTopic").as_string();
        targetTopic = node->get_parameter("gcopter.TargetTopic").as_string();
        odomTopic = node->get_parameter("gcopter.OdomTopic").as_string();
        is_plan_from_ego_pose = node->get_parameter("gcopter.is_plan_from_ego_pose").as_bool();
        publish_trajectory_odom = node->get_parameter("gcopter.PublishTrajectoryOdom").as_bool();
        replan_ego_pose_backward_steps =
            node->get_parameter("gcopter.Replan.ego_pose_backward_steps").as_int();
        replan_wpt_safeDis = node->get_parameter("gcopter.Replan.wpt_safeDis").as_double();
        replan_velocity_threshold =
            node->get_parameter("gcopter.Replan.velocity_threshold").as_double();
        replan_use_prev_traj = node->get_parameter("gcopter.Replan.use_prev_traj").as_bool();
        cross_hole.enable = node->get_parameter("gcopter.CrossHole.Enable").as_bool();
        cross_hole.image_path = node->get_parameter("gcopter.CrossHole.ImagePath").as_string();
        const std::vector<double> cross_hole_origin =
            node->get_parameter("gcopter.CrossHole.ImageOrigin").as_double_array();
        if (cross_hole_origin.size() >= 2)
        {
            cross_hole.image_origin = Eigen::Vector2d(cross_hole_origin[0], cross_hole_origin[1]);
        }
        cross_hole.image_resolution =
            node->get_parameter("gcopter.CrossHole.ImageResolution").as_double();
        cross_hole.black_threshold =
            node->get_parameter("gcopter.CrossHole.BlackThreshold").as_int();
        cross_hole.morph_close_px = node->get_parameter("gcopter.CrossHole.MorphClosePx").as_int();
        cross_hole.remove_component_area_px =
            node->get_parameter("gcopter.CrossHole.RemoveComponentAreaPx").as_int();
        cross_hole.detect_dilate_px =
            node->get_parameter("gcopter.CrossHole.DetectDilatePx").as_int();
        cross_hole.sample_dt = node->get_parameter("gcopter.CrossHole.SampleDt").as_double();
        cross_hole.min_cross_black_pixels =
            node->get_parameter("gcopter.CrossHole.MinCrossBlackPixels").as_int();
        cross_hole.min_cross_length_m =
            node->get_parameter("gcopter.CrossHole.MinCrossLength").as_double();
        cross_hole.min_cross_duration =
            node->get_parameter("gcopter.CrossHole.MinCrossDuration").as_double();
        cross_hole.max_white_gap_pixels =
            node->get_parameter("gcopter.CrossHole.MaxWhiteGapPixels").as_int();
        cross_hole.max_white_gap_time =
            node->get_parameter("gcopter.CrossHole.MaxWhiteGapTime").as_double();
        cross_hole.merge_gap_time =
            node->get_parameter("gcopter.CrossHole.MergeGapTime").as_double();
        cross_hole.pre_time = node->get_parameter("gcopter.CrossHole.PreTime").as_double();
        cross_hole.post_time = node->get_parameter("gcopter.CrossHole.PostTime").as_double();
        directional_access.enable =
            node->get_parameter("gcopter.DirectionalAccess.Enable").as_bool();
        directional_access.block_up_image_path =
            node->get_parameter("gcopter.DirectionalAccess.BlockUpImagePath").as_string();
        directional_access.block_down_image_path =
            node->get_parameter("gcopter.DirectionalAccess.BlockDownImagePath").as_string();
        directional_access.block_left_image_path =
            node->get_parameter("gcopter.DirectionalAccess.BlockLeftImagePath").as_string();
        directional_access.block_right_image_path =
            node->get_parameter("gcopter.DirectionalAccess.BlockRightImagePath").as_string();
        const std::vector<double> directional_access_origin =
            node->get_parameter("gcopter.DirectionalAccess.ImageOrigin").as_double_array();
        if (directional_access_origin.size() >= 2)
        {
            directional_access.image_origin =
                Eigen::Vector2d(directional_access_origin[0], directional_access_origin[1]);
        }
        directional_access.image_resolution =
            node->get_parameter("gcopter.DirectionalAccess.ImageResolution").as_double();
        directional_access.black_threshold =
            node->get_parameter("gcopter.DirectionalAccess.BlackThreshold").as_int();
        directional_access.morph_close_px =
            node->get_parameter("gcopter.DirectionalAccess.MorphClosePx").as_int();
        directional_access.detect_dilate_px =
            node->get_parameter("gcopter.DirectionalAccess.DetectDilatePx").as_int();
        directional_access.apply_to_both_cells =
            node->get_parameter("gcopter.DirectionalAccess.ApplyToBothCells").as_bool();
        directional_access.strict_diagonal =
            node->get_parameter("gcopter.DirectionalAccess.StrictDiagonal").as_bool();
        voxelWidth = node->get_parameter("gcopter.VoxelWidth").as_double();
        maxVelMag = node->get_parameter("gcopter.MaxVelMag").as_double();
        maxAccMag = node->get_parameter("gcopter.MaxAccMag").as_double();
        safeDisMag = node->get_parameter("gcopter.SafeDisMag").as_double();
        spaciousSafeDis = node->get_parameter("gcopter.SpaciousSafeDis").as_double();
        speedEps = node->get_parameter("gcopter.SpeedEps").as_double();
        weightT = node->get_parameter("gcopter.WeightT").as_double();
        chiVec = node->get_parameter("gcopter.ChiVec").as_double_array();
        smoothingEps = node->get_parameter("gcopter.SmoothingEps").as_double();
        integralIntervs = node->get_parameter("gcopter.IntegralIntervs").as_int();
        jps_safe_dis = node->get_parameter("gcopter.JPS_SafeDis").as_double();
        endpoint_optimize_max_distance =
            node->get_parameter("gcopter.EndpointOptimize.MaxDistance").as_double();
        endpoint_optimize_max_expanded_cells = static_cast<int>(
            node->get_parameter("gcopter.EndpointOptimize.MaxExpandedCells").as_int());
        is_omni = node->get_parameter("gcopter.is_omni").as_bool();
        kino_jps_cut_traj_length =
            node->get_parameter("gcopter.Kino_JPS.Cut_Traj_Length").as_double();
        kino_jps_sample_time = node->get_parameter("gcopter.Kino_JPS.Sample_Time").as_double();
        kino_jps_yaw_weight = node->get_parameter("gcopter.Kino_JPS.Yaw_Weight").as_double();
        kino_jps_distance_weight =
            node->get_parameter("gcopter.Kino_JPS.Distance_Weight").as_double();
        kino_jps_max_vel = node->get_parameter("gcopter.Kino_JPS.Max_Vel").as_double();
        kino_jps_max_acc = node->get_parameter("gcopter.Kino_JPS.Max_Acc").as_double();
        lbfgs_mem_size = node->get_parameter("gcopter.Lbfgs.Mem_Size").as_int();
        lbfgs_past = node->get_parameter("gcopter.Lbfgs.Past").as_int();
        lbfgs_min_step = node->get_parameter("gcopter.Lbfgs.Min_Step").as_double();
        lbfgs_g_epsilon = node->get_parameter("gcopter.Lbfgs.G_Epsilon").as_double();
        lbfgs_delta = node->get_parameter("gcopter.Lbfgs.Delta").as_double();
        lbfgs_max_linesearch = node->get_parameter("gcopter.Lbfgs.Max_LineSearch").as_int();
        lbfgs_max_iterations = node->get_parameter("gcopter.Lbfgs.Max_Iterations").as_int();
    }
};

class GlobalPlanner
{
  public:
    GlobalPlanner(const Config &conf, rclcpp::Node::SharedPtr &node_);
    void odomCallBack(const nav_msgs::msg::Odometry::SharedPtr msg);
    void mapCallBack(const sdf_interfaces::msg::SdfMap::SharedPtr msg);
    void FSMCallBack_Timer();
    void targetCallBack(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void forceReplanCallBack(const std_msgs::msg::Empty::SharedPtr msg);
    void publishESDF();
    void publishMincoTrajectory(const MincoTraj_Params &traj_params);
    bool fillTrajectoryOdom(const Trajectory<5, 2> &source_traj, double elapsed_time,
                            nav_msgs::msg::Odometry &odom_msg);
    void publishTrajectoryOdom(double elapsed_time);
    bool JPS_FrontSearch(JPS::JPS2DSearch &jps_search, const Eigen::Vector2d &start,
                         const Eigen::Vector2d &goal, std::vector<Eigen::Vector2d> &route);
    void JPS_KinoOptimize(JPS::JPS2DSearch &jps_search, std::vector<Eigen::Vector2d> &route,
                          FlatTrajData &flat_traj_, const Eigen::Matrix<double, 2, 3> &start_state,
                          const Eigen::Matrix<double, 2, 3> &goal_state);
    void plan(Eigen::Vector2d start, Eigen::Vector2d goal);

    void GetTimeofClosestPointInTraj(const Eigen::Vector2d &pos_input,
                                     Eigen::Matrix<double, 2, 3> &state, double &time);
    void GetTimeofClosestPointInTraj(const Eigen::Vector2d &pos_input,
                                     Eigen::Matrix<double, 2, 3> &state_out,
                                     std::vector<Eigen::Vector2d> &traj_points_out);
    void ConstructRealWorldTraj();
    bool CheckTrajCollision(MincoTraj_Params &trajParams, const double safeDis);
    void CheckTrajSpacity(MincoTraj_Params &trajParams, const double safeDis);

  private:
    void navigationGoal(const plan_interfaces::msg::NavigationGoal &msg);
    void navigationControl(const plan_interfaces::msg::NavigationControl &msg);
    void navigationEvent(const std::string &state, const std::string &reason,
                         bool endpoint = false);
    void queueGoal(const plan_interfaces::msg::NavigationGoal::SharedPtr msg);
    void previewSegment(const std::shared_ptr<plan_interfaces::srv::PreviewNavigationSegment::Request> request,
                        std::shared_ptr<plan_interfaces::srv::PreviewNavigationSegment::Response> response);
    plan_interfaces::NavigationIdentityGate queue_identity_gate_;
    bool queue_enabled_{false}, pending_queue_goal_{false};
    std::string navigation_session_;
    uint64_t navigation_generation_{0}, map_revision_{0};
    geometry_msgs::msg::PoseStamped queued_pose_;
    rclcpp::Subscription<plan_interfaces::msg::NavigationGoal>::SharedPtr queue_sub_;
    rclcpp::Service<plan_interfaces::srv::PreviewNavigationSegment>::SharedPtr preview_service_;
    Config config;

    tbb::global_control tbb_thread_limit;

    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<sdf_interfaces::msg::SdfMap>::SharedPtr subscription_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr targetSub;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr forceReplanSub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odomSub;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_esdf;
    rclcpp::Publisher<plan_interfaces::msg::MincoTrajectory>::SharedPtr traj_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr trajectory_odom_pub;
    rclcpp::TimerBase::SharedPtr timer_;

    bool fusion_mode_{false}, fusion_plan_succeeded_{false};
    std::mutex fusion_mutex_;
    std::string fusion_discard_goal_id_, fusion_path_goal_id_;
    bool fusion_discard_seen_{false}, fusion_discard_pending_{false};
    plan_interfaces::msg::NavigationGoal fusion_inbox_, fusion_goal_, fusion_paused_goal_;
    bool fusion_paused_goal_pending_{false};
    bool fusion_pending_{false}, fusion_control_enabled_{true}, fusion_completed_{false};
    rclcpp::CallbackGroup::SharedPtr fusion_group_;
    rclcpp::Subscription<plan_interfaces::msg::NavigationGoal>::SharedPtr fusion_goal_sub_;
    rclcpp::Subscription<plan_interfaces::msg::NavigationEvent>::SharedPtr fusion_event_sub_;
    rclcpp::Subscription<plan_interfaces::msg::NavigationControl>::SharedPtr fusion_control_sub_;
    rclcpp::Publisher<plan_interfaces::msg::NavigationEvent>::SharedPtr fusion_event_pub_;
    bool mapInitialized = false;
    bool odomInitialized = false;
    bool goalInitialized = false;
    Eigen::Vector2d last_goal;
    double goal_yaw = 0.0;
    double last_goal_yaw = 0.0;

    bool goal_changed = false;
    bool have_plan = false;
    bool prev_velocity_above_threshold = true; // 上一次速度是否高于阈值，用于检测高→低转换

    MincoTraj_Params trajParams_output_pre;
    MincoTraj_Params trajParams_output;
    Trajectory<5, 2> traj_pre;
    Trajectory<5, 2> traj;

    MincoTraj_Params trajParams_output_pre_real_world;
    MincoTraj_Params trajParams_output_real_world;
    Trajectory<5, 2> traj_pre_real_world;
    Trajectory<5, 2> traj_real_world;

    sdf_map::SDFMap sdfMap;
    CrossHoleChecker crossHoleChecker;
    DirectionalAccessMap directionalAccessMap;
    Visualizer visualizer;
    std::vector<Eigen::Vector2d> startGoal;
    nav_msgs::msg::Odometry odom;
    double trajStamp;
    double trajectory_odom_yaw = 0.0;
};

#endif // GLOBAL_PLANNING_HPP
