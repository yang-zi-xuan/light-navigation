#pragma once

#include "sdf_map.hpp"
#include "sdf_interfaces/msg/sdf_map.hpp"
#include "sdf_interfaces/msg/sdf_observation.hpp"
#include "height_projection.hpp"
#include "static_obstacle_history.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>

#include <opencv2/core.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>
#include <condition_variable>
#include <thread>

#include <Eigen/Dense>

#include <tbb/global_control.h>

#define D_NUM 4

struct Config
{
    std::string image_path_;
    std::string prior_free_map_path_;
    int obstacle_threshold_;
    std::vector<double> map_bounds_;
    std::vector<double> image_origin_;
    double image_resolution_;
    double map_resolution_;
    g1_navigation::ObstacleHeightBand obstacle_height_band_;
    std::string obstacle_height_reference_;
    double ground_z_m_;
    std::string odom_topic_;
    std::string odom_child_frame_;
    double odom_timeout_s_;
    bool rolling_enabled_;
    double rolling_size_m_, rolling_update_period_s_, rolling_guard_margin_m_;
    bool history_enabled_;
    std::string history_topic_;
    g1_navigation::StaticHistoryConfig history_config_;

    double sdf_eps_;                 // 允许最大的sdf误差
    int sdf_check_stride_;           // 检测sdf是否正确的间隔/步长
    int max_cell_count_;             // 地图最大格子数（与自定义消息类型有关）
    int parallel_compute_threshold_; // 决定执行全量并行更新的阈值
    int prior_obstacle_cnt_;         // 先验障碍物保留数量

    bool time_logging_;

    Config(rclcpp::Node *node)
    {
        // cloud_bridge 命名空间参数
        node->declare_parameter("cloud_bridge.image_path", std::string(""));
        node->declare_parameter("cloud_bridge.prior_free_map_path", std::string(""));
        node->declare_parameter("cloud_bridge.obstacle_gray_threshold", 128);
        node->declare_parameter("cloud_bridge.map_bounds_m",
                                std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
        node->declare_parameter("cloud_bridge.image_origin_m", std::vector<double>{0.0, 0.0});
        node->declare_parameter("cloud_bridge.image_resolution_m_per_pixel", 0.05);
        node->declare_parameter("cloud_bridge.map_resolution_m_per_cell", 0.05);
        node->declare_parameter("cloud_bridge.obstacle_height_reference", std::string("relative_to_odometry"));
        node->declare_parameter("cloud_bridge.ground_z_m", 0.0);
        node->declare_parameter("cloud_bridge.odom_topic", std::string("/Odometry_to_base_link"));
        node->declare_parameter("cloud_bridge.odom_child_frame", std::string("g1_lidar_base"));
        node->declare_parameter("cloud_bridge.odom_timeout_s", 1.0);
        node->declare_parameter("cloud_bridge.rolling_enabled", false);
        node->declare_parameter("cloud_bridge.rolling_size_m", 200.0);
        node->declare_parameter("cloud_bridge.rolling_update_period_s", 10.0);
        node->declare_parameter("cloud_bridge.rolling_guard_margin_m", 25.0);
        node->declare_parameter("cloud_bridge.obstacle_min_height_m", -0.5);
        node->declare_parameter("cloud_bridge.obstacle_max_height_m", 0.5);
        node->declare_parameter("cloud_bridge.obstacle_min_points", 1);
        node->declare_parameter("cloud_bridge.history.enabled", false);
        node->declare_parameter("cloud_bridge.history.evidence_topic", std::string("/rog_map/ray_evidence"));
        node->declare_parameter("cloud_bridge.history.voxel_resolution_m", 0.1);
        node->declare_parameter("cloud_bridge.history.promote_frames", 20);
        node->declare_parameter("cloud_bridge.history.promote_span_s", 5.0);
        node->declare_parameter("cloud_bridge.history.clear_frames", 8);
        node->declare_parameter("cloud_bridge.history.clear_span_s", 2.0);
        node->declare_parameter("cloud_bridge.history.free_max_gap_s", 0.5);
        node->declare_parameter("cloud_bridge.history.candidate_ttl_s", 30.0);
        node->declare_parameter("cloud_bridge.history.max_confirmed_voxels", 10000000);
        node->declare_parameter("cloud_bridge.history.max_candidates", 200000);
        node->declare_parameter("cloud_bridge.history.max_free_evidence", 200000);
        node->declare_parameter("cloud_bridge.history.max_frame_points", 60000);
        node->declare_parameter("cloud_bridge.history.sweep_quota", 2048);
        // sdf_map 命名空间参数
        node->declare_parameter("sdf_map.prior_obstacle_count", 5000);
        node->declare_parameter("sdf_map.parallel_compute_threshold", 100);
        node->declare_parameter("sdf_map.sdf_eps_m", 0.1);
        node->declare_parameter("sdf_map.sdf_check_stride", 50);
        node->declare_parameter("sdf_map.max_cell_count", 100000);
        node->declare_parameter("sdf_map.time_logging", false);

        image_path_ = node->get_parameter("cloud_bridge.image_path").as_string();
        prior_free_map_path_ = node->get_parameter("cloud_bridge.prior_free_map_path").as_string();
        obstacle_threshold_ = node->get_parameter("cloud_bridge.obstacle_gray_threshold").as_int();
        map_bounds_ = node->get_parameter("cloud_bridge.map_bounds_m").as_double_array();
        image_origin_ = node->get_parameter("cloud_bridge.image_origin_m").as_double_array();
        image_resolution_ =
            node->get_parameter("cloud_bridge.image_resolution_m_per_pixel").as_double();
        map_resolution_ = node->get_parameter("cloud_bridge.map_resolution_m_per_cell").as_double();
        obstacle_height_band_ = {
            node->get_parameter("cloud_bridge.obstacle_min_height_m").as_double(),
            node->get_parameter("cloud_bridge.obstacle_max_height_m").as_double(),
            static_cast<int>(node->get_parameter("cloud_bridge.obstacle_min_points").as_int())};
        obstacle_height_reference_ =
            node->get_parameter("cloud_bridge.obstacle_height_reference").as_string();
        ground_z_m_ = node->get_parameter("cloud_bridge.ground_z_m").as_double();
        odom_topic_ = node->get_parameter("cloud_bridge.odom_topic").as_string();
        odom_child_frame_ = node->get_parameter("cloud_bridge.odom_child_frame").as_string();
        odom_timeout_s_ = node->get_parameter("cloud_bridge.odom_timeout_s").as_double();
        rolling_enabled_ = node->get_parameter("cloud_bridge.rolling_enabled").as_bool();
        rolling_size_m_ = node->get_parameter("cloud_bridge.rolling_size_m").as_double();
        rolling_update_period_s_ = node->get_parameter("cloud_bridge.rolling_update_period_s").as_double();
        rolling_guard_margin_m_ = node->get_parameter("cloud_bridge.rolling_guard_margin_m").as_double();
        history_enabled_ = node->get_parameter("cloud_bridge.history.enabled").as_bool();
        history_topic_ = node->get_parameter("cloud_bridge.history.evidence_topic").as_string();
        history_config_.resolution_m = node->get_parameter("cloud_bridge.history.voxel_resolution_m").as_double();
        history_config_.promote_frames = node->get_parameter("cloud_bridge.history.promote_frames").as_int();
        history_config_.promote_span_s = node->get_parameter("cloud_bridge.history.promote_span_s").as_double();
        history_config_.clear_frames = node->get_parameter("cloud_bridge.history.clear_frames").as_int();
        history_config_.clear_span_s = node->get_parameter("cloud_bridge.history.clear_span_s").as_double();
        history_config_.free_max_gap_s = node->get_parameter("cloud_bridge.history.free_max_gap_s").as_double();
        history_config_.candidate_ttl_s = node->get_parameter("cloud_bridge.history.candidate_ttl_s").as_double();
        history_config_.max_confirmed_voxels = node->get_parameter("cloud_bridge.history.max_confirmed_voxels").as_int();
        history_config_.max_candidates = node->get_parameter("cloud_bridge.history.max_candidates").as_int();
        history_config_.max_free_evidence = node->get_parameter("cloud_bridge.history.max_free_evidence").as_int();
        history_config_.max_frame_points = node->get_parameter("cloud_bridge.history.max_frame_points").as_int();
        history_config_.sweep_quota = node->get_parameter("cloud_bridge.history.sweep_quota").as_int();
        prior_obstacle_cnt_ = node->get_parameter("sdf_map.prior_obstacle_count").as_int();
        parallel_compute_threshold_ =
            node->get_parameter("sdf_map.parallel_compute_threshold").as_int();
        sdf_eps_ = node->get_parameter("sdf_map.sdf_eps_m").as_double();
        sdf_check_stride_ = node->get_parameter("sdf_map.sdf_check_stride").as_int();
        max_cell_count_ = node->get_parameter("sdf_map.max_cell_count").as_int();
        time_logging_ = node->get_parameter("sdf_map.time_logging").as_bool();
    }
};

class Component_Map_Bridge : public rclcpp::Node
{
  public:
    Component_Map_Bridge(const rclcpp::NodeOptions &options);
    ~Component_Map_Bridge() override;

  private:
    friend class MapBridgeOdometryTestPeer;
    friend class MapBridgeObservationTestPeer;
    friend class MapBridgeRollingTestPeer;
    friend class MapBridgeHistoryTestPeer;

    struct RollingSnapshot {
        Eigen::Vector2d origin;
        sdf_map::SDFMap sdf;
        std::vector<uint8_t> obstacle;
        std::vector<Eigen::Vector2i> last_obstacles;
    };
    void rollingWorker();
    bool adoptRollingSnapshot();
    bool rollingWindowCoversCurrentPosition(const Eigen::Vector2d &origin,
                                           const Eigen::Vector2i &size);
    void recordRollingProjection();

    void timerCallback();
    void loadStaticImage();      // 加载先验地图
    bool validateAndLogConfig(); // 验证参数格式以及打印参数
    bool initSDFMap();

    void dynamicPointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void historyEvidenceCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void refreshHistoryProjection(double reference_z_m);
    void publishHistoryStatus();
    void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    bool currentHeightReference(double &reference_z_m);
    void identifyDynamicObstacles(
        std::vector<pcl::PointXYZ> &sorted_points, double reference_z_m);
    bool addDynamicObstacles();                     // add 当前时刻新增障碍物
    bool removeDynamicObstacles();                  // remove 上一时刻变为空地的障碍物

    Eigen::Vector2d gridToWorld(const Eigen::Vector2i &coord);
    Eigen::Vector2i worldToGrid(const Eigen::Vector2d &pos);
    Eigen::Vector2i imgToGrid(const Eigen::Vector2i &coord);
    Eigen::Vector2i gridToImg(const Eigen::Vector2i &coord);

    int coordToId(const Eigen::Vector2i &coord);
    bool isStaticObstacle(const int &idx, const int &idy);
    bool isStaticObstacle(const Eigen::Vector2i &id);
    bool isPriorFreeCell(const Eigen::Vector2i &grid_coord);
    bool isInImg(const Eigen::Vector2i &id);
    bool isInMap(const Eigen::Vector2i &grid_coord);

    void pubStaticImg();
    void pubPriorFreeMap();
    void pubTestPcd(); // 发布当前时刻识别到的障碍物点云

    void pubCustomSDFMessage(const bool &initialize_); // 发布自定义sdf信息
    sdf_interfaces::msg::Vec2i ptoVec2i(const Eigen::Vector2i &point);
    sdf_interfaces::msg::Vec2d ptoVec2d(const Eigen::Vector2d &point);

  private:
    rclcpp::Publisher<sdf_interfaces::msg::SdfMap>::SharedPtr sdf_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr dynamic_publisher_;
    rclcpp::Publisher<sdf_interfaces::msg::SdfObservation>::SharedPtr observation_publisher_;
    uint64_t sdf_revision_{1};
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr dynamic_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr history_subscriber_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr history_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr history_status_publisher_;
    rclcpp::TimerBase::SharedPtr history_timer_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr static_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr prior_free_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::CallbackGroup::SharedPtr map_update_cb_group_;
    rclcpp::CallbackGroup::SharedPtr odom_cb_group_;

    Config config;

    static constexpr int dx[D_NUM] = {0, 0, 1, -1};
    static constexpr int dy[D_NUM] = {1, -1, 0, 0};
    tbb::global_control tbb_thread_limit;

    cv::Mat image_static;
    cv::Mat image_static_free;

    // 存储先验地图的信息
    Eigen::Vector2i image_size;
    Eigen::Vector2i map_size;
    Eigen::Vector2d map_origin;
    Eigen::Vector2d image_origin;
    double image_resolution;
    double map_resolution;

    // 与坐标变换有关
    double image_map_ratio, map_image_ratio;
    Eigen::Vector2d image_to_map_offset, map_to_image_offset;

    bool initialized = false;
    builtin_interfaces::msg::Time obstacle_source_stamp_; // Input observation time, map callback group.
    bool obstacle_source_received_ = false; // Only committed, strictly newer source frames change geometry.
    // 只保护高度参考快照；SDF 计算始终在释放此锁后执行。
    std::mutex odom_mutex_;
    bool odom_received_ = false;
    double odom_z_m_ = 0.0;
    Eigen::Vector2d odom_xy_m_{Eigen::Vector2d::Zero()};
    int64_t odom_stamp_ns_ = 0;
    std::chrono::steady_clock::time_point odom_received_at_;
    // sdfMap
    sdf_map::SDFMap sdfMap;
    // Construction and reclamation run on a single background worker. The
    // callback swaps a complete SDF carrying the previous world projection,
    // then applies the current obstacle delta before publishing.
    std::mutex rolling_mutex_;
    std::condition_variable rolling_wake_;
    bool rolling_stop_ = false;
    bool rolling_retry_requested_ = false;
    std::thread rolling_worker_;
    std::shared_ptr<RollingSnapshot> rolling_pending_, rolling_retired_;
    std::shared_ptr<const std::vector<Eigen::Vector2d>> rolling_projection_world_;
    uint64_t rolling_projection_revision_ = 0;
    uint64_t rolling_projection_history_generation_ = 0;
    std::unique_ptr<g1_navigation::StaticObstacleHistory> history_;
    // Only this worker consumes evidence and creates local projections. ROS map
    // callbacks exchange small requests/shared snapshots, never wait on set IO.
    struct HistoryWindowRequest {
        bool valid{false}; std::array<double,4> bounds{}; double min_z{},max_z{};
        bool operator==(const HistoryWindowRequest&o)const {
            return valid==o.valid&&bounds==o.bounds&&min_z==o.min_z&&max_z==o.max_z;
        }
    };
    struct HistoryProjection {
        HistoryWindowRequest request; uint64_t revision{};
        std::vector<Eigen::Vector2d> points;
    };
    struct HistoryStats {
        std::size_t confirmed{},candidates{},free_evidence{},hits{},frees{};
        uint64_t revision{},clear_revision{},frames{},promoted{},cleared{},rejections{},dropped{};
        int64_t stamp{};
    };
    void historyWorker();
    HistoryWindowRequest historyWindow(const Eigen::Vector2d &origin,const Eigen::Vector2i &size)const;
    std::mutex history_mutex_; std::condition_variable history_wake_;
    bool history_stop_{false}; std::thread history_worker_;
    std::vector<g1_navigation::HistoryRayEvidence> history_input_;
    int64_t history_input_stamp_{0},history_received_stamp_{0};
    std::size_t history_input_hits_{0},history_input_frees_{0};
    HistoryWindowRequest history_requests_[2];
    std::shared_ptr<const HistoryProjection> history_snapshots_[2];
    HistoryStats history_stats_;
    std::vector<Eigen::Vector2d> history_projection_world_;
    uint64_t history_projection_revision_ = std::numeric_limits<uint64_t>::max();
    uint64_t history_projection_generation_ = 0;
    double history_projection_reference_z_ = std::numeric_limits<double>::quiet_NaN();
    double history_projection_max_z_ = std::numeric_limits<double>::quiet_NaN();
    uint64_t history_accepted_frames_{0}, history_promoted_total_{0}, history_cleared_total_{0};
    uint64_t history_capacity_rejections_{0};
    std::size_t history_last_hit_points_{0}, history_last_free_points_{0};
    std::chrono::steady_clock::time_point rolling_last_adopted_at_;
    bool rolling_geometry_changed_ = false;

    std::vector<uint8_t> obstacle_;
    /*
        用位运算，第1位表示当前是否被标记为障碍，即 obstacle_[id] |= 2
        第0位表示上一时刻是否被标记为障碍

        在addDynamicObstacles里
        对于当前更新范围的栅格点，如果 obstacle_[id] == 2，则表示是新加入的点，执行setobstacle操作
        如果 obstacle_[id] == 3，则表明之前已经被set过了，故不进行操作
        同时，对于 obstacle_[id] >= 2 的，我们都更新为 obstacle_[id] = 1

        在removeDynamicObstacles里
        我们只需要删掉上一刻更新范围里 obstacle_[id] == 1 的点即可

        先remove再add
    */
    std::vector<Eigen::Vector2i> last_obstacles_;
    std::vector<Eigen::Vector2i> curr_obstacles_, curr_detected_obstacles_, static_obstacles_;
    std::vector<Eigen::Vector2i> prior_free_cells_;
    std::vector<uint8_t> prior_free_map;
    bool prior_free_valid_ = false;

    // 更新次数及时间统计
    std::chrono::high_resolution_clock::time_point time_start_preprocess, time_end_preprocess;
    std::chrono::high_resolution_clock::time_point time_start_esdf_update_, time_end_esdf_update_;

    long long compute_time_count_;
    // 1) preprocess: 包含点云处理（receive+process）和设置障碍物（remove+add+check）
    double avg_preprocess_ms = 0.0;
    // 2) update ESDF: 计算 esdf 的时间
    double avg_esdf_update_ms = 0.0;
};

// 坐标变换函数
inline Eigen::Vector2d Component_Map_Bridge::gridToWorld(const Eigen::Vector2i &coord)
{
    return map_origin + (coord.cast<double>() + Eigen::Vector2d::Constant(0.5)) * map_resolution;
}

inline Eigen::Vector2i Component_Map_Bridge::worldToGrid(const Eigen::Vector2d &pos)
{
    return (((pos - map_origin).array() / map_resolution).floor()).matrix().cast<int>();
}

inline Eigen::Vector2i Component_Map_Bridge::imgToGrid(const Eigen::Vector2i &coord)
{
    return (image_map_ratio * coord.cast<double>() + image_to_map_offset)
        .array()
        .round()
        .matrix()
        .cast<int>();
}

inline Eigen::Vector2i Component_Map_Bridge::gridToImg(const Eigen::Vector2i &coord)
{
    return (map_image_ratio * coord.cast<double>() + map_to_image_offset)
        .array()
        .round()
        .matrix()
        .cast<int>();
}

inline bool Component_Map_Bridge::isInMap(const Eigen::Vector2i &grid_coord)
{
    return grid_coord.x() >= 0 && grid_coord.x() < map_size(0) && grid_coord.y() >= 0 &&
           grid_coord.y() < map_size(1);
}

// Register as a component
RCLCPP_COMPONENTS_REGISTER_NODE(Component_Map_Bridge)
