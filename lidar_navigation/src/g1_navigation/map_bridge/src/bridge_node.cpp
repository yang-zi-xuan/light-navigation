// 将静态灰度地图与 /rog_map/occ 点云合成为二维 SDF，发布给全局规划器。
// 固定图初始化与动态更新共用地图回调组。滚动底层由独立后台准备，
// 通过短指针交接后在同一动态帧内融合并发布，旧数组由后台释放。
#include "bridge_node.hpp"

#include <opencv2/opencv.hpp>
#include <pcl_conversions/pcl_conversions.h>

#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/blocked_range2d.h>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <thread>
#include <tbb/task_arena.h>
#include <cstring>
#include <sstream>

// 读取并校验地图配置，加载静态图和可选先验空闲图，建立地图发布与更新回调。
Component_Map_Bridge::Component_Map_Bridge(const rclcpp::NodeOptions &options)
    : Node("pointcloud_publisher", options), config(this),
      tbb_thread_limit(tbb::global_control::max_allowed_parallelism, 4)
{
    if (!validateAndLogConfig())
        return;

    if (!config.rolling_enabled_)
    {
        if (config.image_path_.empty())
        {
            RCLCPP_ERROR(get_logger(), "Image path is empty!");
            return;
        }
        image_static = cv::imread(config.image_path_, cv::IMREAD_GRAYSCALE);
        if (image_static.empty())
        {
            RCLCPP_ERROR(get_logger(), "Failed to load image: %s", config.image_path_.c_str());
            return;
        }
        if (!config.prior_free_map_path_.empty())
        {
            image_static_free = cv::imread(config.prior_free_map_path_, cv::IMREAD_GRAYSCALE);
            if (image_static_free.empty())
            {
                RCLCPP_ERROR(get_logger(), "Failed to load prior_free_map: %s",
                             config.prior_free_map_path_.c_str());
                return;
            }
            if (image_static_free.cols != image_static.cols ||
                image_static_free.rows != image_static.rows)
            {
                RCLCPP_ERROR(get_logger(),
                             "prior_free_map size (%d, %d) does not match static image size (%d, %d)",
                             image_static_free.cols, image_static_free.rows, image_static.cols,
                             image_static.rows);
                return;
            }
            prior_free_valid_ = true;
        }
    }

    // 初始化地图变量
    image_size = Eigen::Vector2i(image_static.cols, image_static.rows);
    image_origin = Eigen::Vector2d(config.image_origin_[0], config.image_origin_[1]);
    image_resolution = config.image_resolution_;

    map_resolution = config.map_resolution_;
    map_origin = Eigen::Vector2d(config.map_bounds_[0], config.map_bounds_[2]);
    map_size = Eigen::Vector2i(
        static_cast<int>((config.map_bounds_[1] - config.map_bounds_[0]) / map_resolution),
        static_cast<int>((config.map_bounds_[3] - config.map_bounds_[2]) / map_resolution));

    image_map_ratio = image_resolution / map_resolution;
    image_to_map_offset = (image_origin - map_origin) / map_resolution;
    map_image_ratio = map_resolution / image_resolution;
    map_to_image_offset = (map_origin - image_origin) / image_resolution;

    if (!config.rolling_enabled_ && !initSDFMap())
        return;
    // 自定义 SDF 消息发布器，主题名为 "sdf_map"
    // 使用 reliable + volatile：SdfMap 数据量大，需要可靠传输
    // 禁用 intra-process：跨进程通信到 gcopter
    // SDF 是完整快照，规划端只需要最新一张。保留一份可靠的持久快照，
    // 避免 1e6 格地图在 DDS KeepLast(10) 中形成积压副本。
    rclcpp::QoS qos_profile(rclcpp::KeepLast(1));
    qos_profile.reliable();
    qos_profile.transient_local();
    rclcpp::PublisherOptions pub_options;
    pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    sdf_publisher_ =
        this->create_publisher<sdf_interfaces::msg::SdfMap>("/sdf_map", qos_profile, pub_options);
    observation_publisher_ = this->create_publisher<sdf_interfaces::msg::SdfObservation>(
        "/g1/sdf_observation", rclcpp::QoS(1).reliable().transient_local());

    map_update_cb_group_ =
        this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = map_update_cb_group_;

    // 完整占据图和高度参考只保留最新待处理样本，避免重计算后继续追赶旧快照。
    auto snapshot_qos = rclcpp::SensorDataQoS().keep_last(1);
    dynamic_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/rog_map/occ", snapshot_qos,
        std::bind(&Component_Map_Bridge::dynamicPointCloudCallback, this, std::placeholders::_1),
        sub_options);

    if (config.history_enabled_)
    {
        history_ = std::make_unique<g1_navigation::StaticObstacleHistory>(config.history_config_);
        history_subscriber_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            config.history_topic_, snapshot_qos,
            std::bind(&Component_Map_Bridge::historyEvidenceCallback, this, std::placeholders::_1),
            sub_options);
        history_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/static_history_obstacles", rclcpp::QoS(1).reliable().transient_local());
        history_status_publisher_ = create_publisher<std_msgs::msg::String>(
            "/g1/static_history/status", rclcpp::QoS(1).reliable().transient_local());
        history_timer_ = create_wall_timer(std::chrono::seconds(1),
            std::bind(&Component_Map_Bridge::publishHistoryStatus, this), map_update_cb_group_);
    }

    if (config.obstacle_height_reference_ == "relative_to_odometry" || config.rolling_enabled_ || history_)
    {
        // 高度接收与 SDF 计算独立调度，每帧投影再短暂加锁取得一致快照。
        odom_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions odom_options;
        odom_options.callback_group = odom_cb_group_;
        odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
            config.odom_topic_, snapshot_qos,
            std::bind(&Component_Map_Bridge::odometryCallback, this, std::placeholders::_1),
            odom_options);
    }

    static_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("/static_map",
                                                                       rclcpp::SensorDataQoS());
    prior_free_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/prior_free_map", rclcpp::SensorDataQoS());

    // 动态障碍物的点云，调试用
    dynamic_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/dynamic_obstacles", rclcpp::SensorDataQoS());

    // 定时器
    timer_ = this->create_wall_timer(std::chrono::milliseconds(100),
                                     std::bind(&Component_Map_Bridge::timerCallback, this),
                                     map_update_cb_group_);

    // 初始化时间统计
    compute_time_count_ = 0;

    // 当前的先验地图之外的障碍物（二维栅格坐标）
    curr_obstacles_.reserve(config.prior_obstacle_cnt_);
    last_obstacles_.reserve(config.prior_obstacle_cnt_);
    try {
        if (history_) history_worker_ = std::thread(&Component_Map_Bridge::historyWorker, this);
        if (config.rolling_enabled_)
            rolling_worker_ = std::thread(&Component_Map_Bridge::rollingWorker, this);
    } catch (...) {
        {std::lock_guard<std::mutex> lock(rolling_mutex_);rolling_stop_=true;}
        {std::lock_guard<std::mutex> lock(history_mutex_);history_stop_=true;}
        rolling_wake_.notify_all();history_wake_.notify_all();
        if(rolling_worker_.joinable())rolling_worker_.join();
        if(history_worker_.joinable())history_worker_.join();
        throw;
    }
}

Component_Map_Bridge::~Component_Map_Bridge()
{
    {
        std::lock_guard<std::mutex> lock(rolling_mutex_);
        rolling_stop_ = true;
    }
    rolling_wake_.notify_all();
    if (rolling_worker_.joinable()) rolling_worker_.join();
    { std::lock_guard<std::mutex> lock(history_mutex_); history_stop_ = true; }
    history_wake_.notify_all();
    if (history_worker_.joinable()) history_worker_.join();
}

void Component_Map_Bridge::rollingWorker()
{
    // This task arena limits static-base preparation to one TBB worker.
    tbb::task_arena arena(1);
    Eigen::Vector2d previous_origin = Eigen::Vector2d::Constant(
        std::numeric_limits<double>::infinity());
    auto next_prepare_at = std::chrono::steady_clock::time_point::min();
    for (;;)
    {
        {
            std::lock_guard<std::mutex> lock(rolling_mutex_);
            if (rolling_stop_) return;
            if (rolling_retry_requested_)
            {
                previous_origin = Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity());
                rolling_retry_requested_ = false;
            }
        }
        Eigen::Vector2d center;
        bool fresh = false;
        {
            std::lock_guard<std::mutex> lock(odom_mutex_);
            fresh = odom_received_ &&
                std::chrono::duration<double>(std::chrono::steady_clock::now() - odom_received_at_).count() <= config.odom_timeout_s_ &&
                std::abs((now().nanoseconds() - odom_stamp_ns_) * 1e-9) <= config.odom_timeout_s_;
            center = odom_xy_m_;
        }
        if (fresh && std::chrono::steady_clock::now() >= next_prepare_at)
        {
            const int cells = static_cast<int>(std::round(config.rolling_size_m_ / map_resolution));
            const Eigen::Vector2d origin =
                ((center.array() / map_resolution).floor() * map_resolution).matrix() -
                Eigen::Vector2d::Constant(cells * map_resolution / 2.0);
            if (origin != previous_origin)
            {
                // Failed allocations also respect the configured retry interval.
                next_prepare_at = std::chrono::steady_clock::now() +
                    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                        std::chrono::duration<double>(config.rolling_update_period_s_));
                try
                {
                    auto next = std::make_shared<RollingSnapshot>();
                    next->origin = origin;
                    std::shared_ptr<const std::vector<Eigen::Vector2d>> projection;
                    {
                        std::lock_guard<std::mutex> lock(rolling_mutex_);
                        projection = rolling_projection_world_;
                    }
                    std::vector<std::array<double,2>> historical;
                    if (history_) {
                        const auto request = historyWindow(origin, Eigen::Vector2i(cells,cells));
                        { std::lock_guard<std::mutex> lock(history_mutex_); history_requests_[1] = request; }
                        history_wake_.notify_one();
                        historical = history_->projection(request.min_z,request.max_z,request.bounds);
                    }
                    arena.execute([&] {
                        next->sdf = sdf_map::SDFMap(Eigen::Vector2i(cells, cells), origin,
                            map_resolution, config.sdf_eps_, config.parallel_compute_threshold_);
                        for (int y = 0; y < cells; ++y)
                            for (int x = 0; x < cells; ++x)
                                next->sdf.setObstacle(Eigen::Vector2i(x, y), false);
                        next->obstacle.assign(static_cast<size_t>(cells) * cells, 0);
                        if (projection)
                        {
                            next->last_obstacles.reserve(projection->size());
                            for (const auto &world : *projection)
                            {
                                if ((world.array() < origin.array()).any() ||
                                    (world.array() >= origin.array() + cells * map_resolution).any())
                                    continue;
                                const Eigen::Vector2i cell =
                                    ((world - origin) / map_resolution).array().floor().matrix().cast<int>();
                                if (!next->sdf.isInMap(cell)) continue;
                                if (next->obstacle[cell.x() + cell.y() * cells]) continue;
                                next->sdf.setObstacleF(cell, true);
                                next->obstacle[cell.x() + cell.y() * cells] = 1;
                                next->last_obstacles.push_back(cell);
                            }
                        }
                        for (const auto &world : historical) {
                            const Eigen::Vector2d p(static_cast<float>(world[0]),static_cast<float>(world[1]));
                            const Eigen::Vector2i cell=((p-origin)/map_resolution).array().floor().matrix().cast<int>();
                            if (!next->sdf.isInMap(cell) || next->obstacle[cell.x()+cell.y()*cells]) continue;
                            next->sdf.setObstacleF(cell,true);
                            next->obstacle[cell.x()+cell.y()*cells]=1;
                            next->last_obstacles.push_back(cell);
                        }
                        next->sdf.updateSDF();
                        next->sdf.resetMem(config.prior_obstacle_cnt_);
                    });
                    {
                        std::lock_guard<std::mutex> lock(rolling_mutex_);
                        rolling_pending_.swap(next);
                    }
                    previous_origin = origin;
                    next_prepare_at = std::chrono::steady_clock::now() +
                        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>(config.rolling_update_period_s_));
                }
                catch (const std::exception &error)
                {
                    RCLCPP_ERROR(get_logger(), "Rolling map preparation failed; retaining current map: %s", error.what());
                }
            }
        }
        std::shared_ptr<RollingSnapshot> retired;
        std::unique_lock<std::mutex> lock(rolling_mutex_);
        retired.swap(rolling_retired_);
        if (rolling_stop_) return;
        // Free large old arrays outside both odometry and handover locks.
        lock.unlock();
        retired.reset();
        lock.lock();
        // Poll lightweight pose/deadline state at 10 Hz, including startup.
        // The large reconstruction is separately limited by next_prepare_at.
        if (rolling_wake_.wait_for(lock, std::chrono::milliseconds(100),
                                  [&] { return rolling_stop_; })) return;
    }
}

bool Component_Map_Bridge::adoptRollingSnapshot()
{
    if (initialized && std::chrono::duration<double>(
        std::chrono::steady_clock::now() - rolling_last_adopted_at_).count() <
        config.rolling_update_period_s_)
        return false;
    std::shared_ptr<RollingSnapshot> next;
    std::shared_ptr<const HistoryProjection> historical;
    {
        std::lock_guard<std::mutex> lock(rolling_mutex_);
        // Keep reclamation bounded and entirely on the worker.
        if (rolling_retired_) return false;
        if (history_ && rolling_pending_) {
            std::lock_guard<std::mutex> history_lock(history_mutex_);
            const auto &snapshot = history_snapshots_[1];
            const auto &origin = rolling_pending_->origin;
            if (!snapshot || snapshot->request.bounds[0]!=origin.x() || snapshot->request.bounds[1]!=origin.y() ||
                snapshot->revision<history_stats_.clear_revision) return false;
            historical=snapshot;
        }
        next.swap(rolling_pending_);
    }
    if (!next) return false;
    if (!rollingWindowCoversCurrentPosition(next->origin, next->sdf.getSize()))
    {
        // Relocalization or a jump during preparation must not replace the
        // live map with a window that misses the current local obstacle area.
        std::lock_guard<std::mutex> lock(rolling_mutex_);
        rolling_retired_ = std::move(next);
        rolling_retry_requested_ = true;
        RCLCPP_WARN(get_logger(), "Discarding outdated rolling window after odometry movement");
        return false;
    }
    if (historical) {
        bool stale;
        { std::lock_guard<std::mutex> lock(history_mutex_);
          stale=historical->revision<history_stats_.clear_revision;
          if(!stale) {
              history_projection_world_=historical->points;
              history_projection_revision_=historical->revision;
              history_projection_reference_z_=historical->request.min_z;
              history_projection_max_z_=historical->request.max_z;
              ++history_projection_generation_;
          } }
        if(stale) {
            std::lock_guard<std::mutex> lock(rolling_mutex_);
            rolling_retired_=std::move(next);rolling_retry_requested_=true;
            return false;
        }
    }
    map_origin = next->origin;
    if (initialized)
        std::swap(sdfMap, next->sdf);
    else
        // The default SDF has uninitialized geometry scalars. Move assignment
        // writes them without reading a nonexistent previous map.
        sdfMap = std::move(next->sdf);
    obstacle_.swap(next->obstacle);
    map_size = sdfMap.getSize();
    last_obstacles_.swap(next->last_obstacles);
    curr_obstacles_.clear();
    curr_detected_obstacles_.clear();
    initialized = true;
    rolling_last_adopted_at_ = std::chrono::steady_clock::now();
    rolling_geometry_changed_ = true;
    {
        std::lock_guard<std::mutex> lock(rolling_mutex_);
        rolling_retired_ = std::move(next);
    }
    return true;
}

void Component_Map_Bridge::recordRollingProjection()
{
    if (!config.rolling_enabled_ || (rolling_projection_revision_ == sdf_revision_ &&
        rolling_projection_history_generation_ == history_projection_generation_)) return;
    auto projection = std::make_shared<std::vector<Eigen::Vector2d>>();
    projection->reserve(curr_detected_obstacles_.size());
    for (const auto &cell : curr_detected_obstacles_) projection->push_back(gridToWorld(cell));
    {
        std::lock_guard<std::mutex> lock(rolling_mutex_);
        rolling_projection_world_ = std::move(projection);
    }
    rolling_projection_revision_ = sdf_revision_;
    rolling_projection_history_generation_ = history_projection_generation_;
}

bool Component_Map_Bridge::rollingWindowCoversCurrentPosition(
    const Eigen::Vector2d &origin, const Eigen::Vector2i &size)
{
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (!odom_received_ ||
        std::chrono::duration<double>(std::chrono::steady_clock::now() - odom_received_at_).count() > config.odom_timeout_s_ ||
        std::abs((now().nanoseconds() - odom_stamp_ns_) * 1e-9) > config.odom_timeout_s_)
        return false;
    const Eigen::Vector2d half_size = size.cast<double>() * (map_resolution / 2.0);
    return ((odom_xy_m_ - origin - half_size).cwiseAbs().array() +
            config.rolling_guard_margin_m_ <= half_size.array() + 1e-9).all();
}

// 输出生效配置；地图边界或图像原点的数组长度不足时拒绝后续初始化。
bool Component_Map_Bridge::validateAndLogConfig()
{
    RCLCPP_INFO(get_logger(), "Image path: %s", config.image_path_.c_str());
    RCLCPP_INFO(get_logger(), "prior_free_map path: %s",
                config.prior_free_map_path_.empty() ? "<disabled>"
                                                    : config.prior_free_map_path_.c_str());
    RCLCPP_INFO(get_logger(), "Obstacle gray threshold: %d", config.obstacle_threshold_);
    RCLCPP_INFO(get_logger(), "Prior obstacle reserve count: %d", config.prior_obstacle_cnt_);
    RCLCPP_INFO(get_logger(), "Max cell count: %d", config.max_cell_count_);
    RCLCPP_INFO(get_logger(), "Parallel compute threshold: %d", config.parallel_compute_threshold_);

    if (config.map_bounds_.size() >= 6)
    {
        RCLCPP_INFO(get_logger(), "Map bounds (m): [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
                    config.map_bounds_[0], config.map_bounds_[1], config.map_bounds_[2],
                    config.map_bounds_[3], config.map_bounds_[4], config.map_bounds_[5]);
    }
    else
    {
        RCLCPP_ERROR(get_logger(),
                     "Invalid parameter: cloud_bridge.map_bounds_m must contain 6 elements");
        return false;
    }

    if (config.image_origin_.size() >= 2)
    {
        RCLCPP_INFO(get_logger(), "Image origin (m): (%.3f, %.3f)", config.image_origin_[0],
                    config.image_origin_[1]);
    }
    else
    {
        RCLCPP_ERROR(get_logger(),
                     "Invalid parameter: cloud_bridge.image_origin_m must contain 2 elements");
        return false;
    }

    RCLCPP_INFO(get_logger(), "Image resolution (m/pixel): %.6f", config.image_resolution_);
    RCLCPP_INFO(get_logger(), "Map resolution (m/cell): %.6f", config.map_resolution_);
    if (!std::isfinite(config.map_resolution_) || config.map_resolution_ <= 0.0 ||
        !std::isfinite(config.rolling_size_m_) || config.rolling_size_m_ <= 0.0 ||
        !std::isfinite(config.rolling_update_period_s_) || config.rolling_update_period_s_ <= 0.0 ||
        !std::isfinite(config.rolling_guard_margin_m_) || config.rolling_guard_margin_m_ < 0.0 ||
        (config.rolling_enabled_ && config.rolling_guard_margin_m_ * 2.0 >= config.rolling_size_m_) ||
        (config.rolling_enabled_ &&
         std::ceil(config.rolling_size_m_ / config.map_resolution_) *
            std::ceil(config.rolling_size_m_ / config.map_resolution_) > config.max_cell_count_))
    {
        RCLCPP_ERROR(get_logger(), "Invalid rolling map size, period, resolution or cell limit");
        return false;
    }
    if (!config.obstacle_height_band_.valid())
    {
        RCLCPP_ERROR(get_logger(), "Invalid obstacle height band or minimum point count");
        return false;
    }
    if (config.history_enabled_ &&
        (!config.history_config_.valid() || config.history_topic_.empty()))
    {
        RCLCPP_ERROR(get_logger(), "Invalid static obstacle history parameters");
        return false;
    }
    if ((config.obstacle_height_reference_ != "relative_to_odometry" &&
         config.obstacle_height_reference_ != "ground_z") ||
        !std::isfinite(config.ground_z_m_) || config.odom_topic_.empty() ||
        !std::isfinite(config.odom_timeout_s_) || config.odom_timeout_s_ <= 0.0)
    {
        RCLCPP_ERROR(get_logger(), "Invalid obstacle height reference, ground_z_m or odometry parameters");
        return false;
    }
    RCLCPP_INFO(get_logger(), "Obstacle height reference: %s, configured ground z: %.3f m",
                config.obstacle_height_reference_.c_str(), config.ground_z_m_);
    RCLCPP_INFO(get_logger(), "Obstacle height band (m): [%.3f, %.3f], minimum points: %d",
                config.obstacle_height_band_.minimum_m, config.obstacle_height_band_.maximum_m,
                config.obstacle_height_band_.minimum_points);
    RCLCPP_INFO(get_logger(), "sdf_epsilon (m): %.6f", config.sdf_eps_);
    RCLCPP_INFO(get_logger(), "sdf_check_stride: %d", config.sdf_check_stride_);
    RCLCPP_INFO(get_logger(), "Debug configs:");
    RCLCPP_INFO(get_logger(), "  time_logging: %s", config.time_logging_ ? "enabled" : "disabled");

    return true;
}

// 扩展配置尺寸以容纳静态图，创建 SDF 与占据缓存，并检查栅格数量上限。
bool Component_Map_Bridge::initSDFMap()
{
    Eigen::Vector2i temp_size;
    const Eigen::Vector2d image_corner =
        image_origin + image_size.cast<double>() * image_resolution;
    RCLCPP_INFO(get_logger(), "Image cols: %d rows: %d", image_static.cols, image_static.rows);
    temp_size =
        (((image_corner - map_origin).array() / map_resolution).ceil()).matrix().cast<int>();
    RCLCPP_INFO(get_logger(), "Temp size: (%d, %d)", temp_size.x(), temp_size.y());
    RCLCPP_INFO(get_logger(), "_______________");
    map_size(0) = std::max(map_size(0), temp_size(0));
    map_size(1) = std::max(map_size(1), temp_size(1));

    const int64_t cell_count = static_cast<int64_t>(map_size.x()) * map_size.y();
    if (map_size.x() <= 0 || map_size.y() <= 0 || cell_count > config.max_cell_count_)
    {
        RCLCPP_ERROR(get_logger(), "SDF map dimensions exceed cell limit before allocation");
        return false;
    }

    sdfMap = sdf_map::SDFMap(map_size, map_origin, map_resolution, config.sdf_eps_,
                             config.parallel_compute_threshold_);

    // 更新 obstacle_ 数组大小以匹配地图大小
    obstacle_.resize(map_size(0) * map_size(1), 0);

    return true;
}

// 首次周期装载静态图并间隔 50 ms 重发五次初始化 SDF；以后周期仅发布先验点云。
void Component_Map_Bridge::timerCallback()
{
    if (config.rolling_enabled_) return;
    if (!initialized)
    {
        loadStaticImage();
        // 发送多次初始化消息以提高可靠性
        for (int i = 0; i < 5; ++i)
        {
            pubCustomSDFMessage(true);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        sdfMap.resetMem(config.prior_obstacle_cnt_);
    }
    else
    {
        // return ;
    }
    pubStaticImg();
    pubPriorFreeMap();
    initialized = true;
}

// 按地图栅格查询灰度图，建立静态占据和先验空闲缓存，再计算初始 SDF。
inline void Component_Map_Bridge::loadStaticImage()
{
    RCLCPP_INFO(
        get_logger(), "SDF Map initialized. mapSize: (%d, %d), origin: (%.3f, %.3f), scale: %.3f",
        sdfMap.mapSize(0), sdfMap.mapSize(1), sdfMap.origin(0), sdfMap.origin(1), map_resolution);
    RCLCPP_INFO(get_logger(),
                "Image to grid transform. img_origin: (%.3f, %.3f), img_resolution: %.3f",
                image_origin.x(), image_origin.y(), image_resolution);

    for (int i = 0; i < map_size(0); ++i)
    {
        for (int j = 0; j < map_size(1); ++j)
        {
            Eigen::Vector2i grid_coord(i, j);
            Eigen::Vector2i img_coord = gridToImg(grid_coord);
            if (isInImg(img_coord))
            {
                bool cell_status = isStaticObstacle(img_coord);
                sdfMap.setObstacle(grid_coord, cell_status);
                if (cell_status)
                    static_obstacles_.push_back(grid_coord);
            }
            else
            {
                sdfMap.setObstacle(grid_coord, false);
            }
        }
    }

    // 空白 G1 地图没有先验空闲层，不为一百万个空单元分配冗余缓存。
    prior_free_map.clear();
    prior_free_cells_.clear();
    if (!image_static_free.empty())
    {
        prior_free_map.assign(map_size(0) * map_size(1), 0);
        for (int i = 0; i < map_size(0); ++i)
        {
            for (int j = 0; j < map_size(1); ++j)
            {
                Eigen::Vector2i grid_coord(i, j);
                Eigen::Vector2i img_coord = gridToImg(grid_coord);
                if (!isInImg(img_coord))
                {
                    continue;
                }

                const bool is_prior_free =
                    image_static_free.at<uchar>(image_size.y() - img_coord.y() - 1, img_coord.x()) <
                    config.obstacle_threshold_;
                if (!is_prior_free)
                {
                    continue;
                }

                prior_free_map[coordToId(grid_coord)] = 1;
                prior_free_cells_.push_back(grid_coord);
            }
        }
    }
    RCLCPP_INFO(get_logger(), "Loaded prior_free_map cells: %zu", prior_free_cells_.size());

    sdfMap.updateSDF();
}

// 高度参考只接收 map 中的新里程计，不把重复缓存当作新样本。
void Component_Map_Bridge::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    const int64_t stamp_ns = static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
                             msg->header.stamp.nanosec;
    if (msg->header.frame_id != "map" || msg->child_frame_id != config.odom_child_frame_ ||
        !std::isfinite(msg->pose.pose.position.x) ||
        !std::isfinite(msg->pose.pose.position.y) ||
        !std::isfinite(msg->pose.pose.position.z))
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                            "Rejecting map reference odometry with invalid frame or XYZ");
        return;
    }
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (stamp_ns <= odom_stamp_ns_ ||
        std::abs((now().nanoseconds() - stamp_ns) * 1e-9) > config.odom_timeout_s_)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                            "Rejecting duplicate, out-of-order or stale height reference odometry");
        return;
    }
    odom_z_m_ = msg->pose.pose.position.z;
    odom_xy_m_ = Eigen::Vector2d(msg->pose.pose.position.x, msg->pose.pose.position.y);
    odom_stamp_ns_ = stamp_ns;
    odom_received_at_ = std::chrono::steady_clock::now();
    odom_received_ = true;
}

// 每帧只取得一次参考高度，采样年龄与接收年龄均须有效。
bool Component_Map_Bridge::currentHeightReference(double &reference_z_m)
{
    reference_z_m = config.ground_z_m_;
    if (config.obstacle_height_reference_ != "relative_to_odometry" && !config.rolling_enabled_)
        return true;

    std::lock_guard<std::mutex> lock(odom_mutex_);
    const double arrival_age_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - odom_received_at_).count();
    const double stamp_age_s = (now().nanoseconds() - odom_stamp_ns_) * 1e-9;
    if (!odom_received_ || arrival_age_s > config.odom_timeout_s_ ||
        std::abs(stamp_age_s) > config.odom_timeout_s_)
        return false;

    if (config.obstacle_height_reference_ == "relative_to_odometry")
        reference_z_m = odom_z_m_;
    return true;
}

// The producer exports only actual, same-scan ray evidence. Missing occupied
// snapshots, FOV exclusion and map sliding never enter this negative-evidence path.
void Component_Map_Bridge::historyEvidenceCallback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    if (!history_) return;
    const auto field_matches = [&](const char *name, uint32_t offset, uint8_t type) {
        return std::count_if(msg->fields.begin(), msg->fields.end(), [&](const auto &field) {
            return field.name == name && field.offset == offset &&
                   field.datatype == type && field.count == 1;
        }) == 1;
    };
    using Field = sensor_msgs::msg::PointField;
    const uint64_t count = static_cast<uint64_t>(msg->width) * msg->height;
    if (msg->header.frame_id != "map" || msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000U ||
        msg->is_bigendian || msg->height != 1 || msg->point_step != 16 ||
        count > config.history_config_.max_frame_points ||
        static_cast<uint64_t>(msg->row_step) != count * 16 || msg->data.size() != count * 16 ||
        !field_matches("x", 0, Field::FLOAT32) || !field_matches("y", 4, Field::FLOAT32) ||
        !field_matches("z", 8, Field::FLOAT32) || !field_matches("evidence", 12, Field::UINT8))
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "Rejecting malformed static-history ray evidence");
        return;
    }
    const int64_t stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
    const double age = (now().nanoseconds() - stamp) * 1e-9;
    if (stamp <= 0 || stamp <= history_received_stamp_ || age < -0.05 || age > config.odom_timeout_s_)
        return;
    // Capture qualification uses the original body-relative band at a fresh
    // paired pose. Confirmed actual XYZ retains this eligibility permanently;
    // later body-Z changes never reclassify old history. Free stays actual XYZ.
    double hit_reference=0;
    bool hit_reference_fresh=false;
    {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        hit_reference_fresh=odom_received_ &&
            std::chrono::duration<double>(std::chrono::steady_clock::now()-odom_received_at_).count()<=config.odom_timeout_s_ &&
            std::abs((now().nanoseconds()-odom_stamp_ns_)*1e-9)<=config.odom_timeout_s_ &&
            std::abs((stamp-odom_stamp_ns_)*1e-9)<=config.odom_timeout_s_;
        hit_reference=odom_z_m_;
    }
    std::vector<g1_navigation::HistoryRayEvidence> evidence;
    evidence.reserve(count);
    std::size_t hits = 0, frees = 0;
    for (std::size_t index = 0; index < count; ++index)
    {
        const uint8_t *record = msg->data.data() + index * 16;
        float x, y, z;
        std::memcpy(&x, record, 4); std::memcpy(&y, record + 4, 4); std::memcpy(&z, record + 8, 4);
        if (record[12] > 1) return; // Reject the complete malformed transaction.
        const bool qualified=hit_reference_fresh && config.obstacle_height_band_.contains(z,hit_reference);
        evidence.push_back({x, y, z, record[12] == 1, qualified});
        if (record[12]) ++hits; else ++frees;
    }
    { std::lock_guard<std::mutex> lock(history_mutex_);
      if (history_input_stamp_) ++history_stats_.dropped;
      history_input_=std::move(evidence); history_input_stamp_=stamp;
      history_input_hits_=hits; history_input_frees_=frees; }
    history_received_stamp_=stamp;
    history_wake_.notify_one();
    // Fusion runs on the next fresh /rog_map/occ frame, retaining its established
    // source stamp and 5 Hz dynamic observation cadence. No cached cloud replay.
}

void Component_Map_Bridge::refreshHistoryProjection(double /*reference_z_m*/)
{
    if (!history_ || !initialized) return;
    const auto request=historyWindow(map_origin,map_size);
    std::shared_ptr<const HistoryProjection> snapshot;
    { std::lock_guard<std::mutex> lock(history_mutex_);
      history_requests_[0]=request;
      for (const auto &candidate:history_snapshots_)
          if(candidate&&candidate->request.bounds==request.bounds &&
             (!snapshot||candidate->revision>snapshot->revision)) snapshot=candidate;
    }
    history_wake_.notify_one();
    // Acquisition already qualified actual XYZ. The historical projection is
    // frozen against later body-Z drift and refreshed only on bbox/revision.
    if (!snapshot || (history_projection_revision_==snapshot->revision &&
        history_projection_reference_z_==snapshot->request.min_z &&
        history_projection_max_z_==snapshot->request.max_z)) return;
    history_projection_world_=snapshot->points;
    history_projection_revision_=snapshot->revision;
    history_projection_reference_z_=snapshot->request.min_z;
    history_projection_max_z_=snapshot->request.max_z;
    ++history_projection_generation_;
}

Component_Map_Bridge::HistoryWindowRequest Component_Map_Bridge::historyWindow(
    const Eigen::Vector2d &origin,const Eigen::Vector2i &size)const
{
    HistoryWindowRequest request; request.valid=true;
    request.bounds={origin.x(),origin.y(),origin.x()+size.x()*map_resolution,origin.y()+size.y()*map_resolution};
    const double r=config.history_config_.resolution_m;
    request.min_z=static_cast<double>(INT32_MIN)*r;
    request.max_z=static_cast<double>(INT32_MAX)*r;
    return request;
}

void Component_Map_Bridge::historyWorker()
{
    auto next_projection=std::chrono::steady_clock::time_point::min();
    for (;;) {
        std::vector<g1_navigation::HistoryRayEvidence> points;
        int64_t stamp=0; std::size_t hits=0,frees=0;
        HistoryWindowRequest requests[2];
        { std::unique_lock<std::mutex> lock(history_mutex_);
          history_wake_.wait_for(lock,std::chrono::milliseconds(100),[&]{return history_stop_||history_input_stamp_!=0;});
          if(history_stop_) return;
          points.swap(history_input_);stamp=history_input_stamp_;history_input_stamp_=0;
          hits=history_input_hits_;frees=history_input_frees_;
          requests[0]=history_requests_[0];requests[1]=history_requests_[1]; }
        try {
            bool cleared_frame=false;
            if(stamp) {
                const auto update=history_->observe(stamp,points);
                if(update.accepted) {
                    cleared_frame=update.cleared!=0;
                    std::lock_guard<std::mutex> lock(history_mutex_);
                    ++history_stats_.frames;history_stats_.hits=hits;history_stats_.frees=frees;
                    history_stats_.promoted+=update.promoted;history_stats_.cleared+=update.cleared;
                    history_stats_.rejections+=update.rejected_capacity;
                }
            }
            const auto revision=history_->revision();
            // Publish the committed evidence revision before either projection.
            // A clear must invalidate old rolling snapshots even while slot0 is
            // ready and slot1 is still being generated.
            { std::lock_guard<std::mutex> lock(history_mutex_);history_stats_.revision=revision;
              if(cleared_frame)history_stats_.clear_revision=revision; }
            if(std::chrono::steady_clock::now()>=next_projection) {
                for(int index=0;index<2;++index) {
                    if(!requests[index].valid) continue;
                    bool changed;
                    { std::lock_guard<std::mutex> lock(history_mutex_);const auto &old=history_snapshots_[index];
                      changed=!old||!(old->request==requests[index])||old->revision!=revision; }
                    if(!changed)continue;
                    auto snapshot=std::make_shared<HistoryProjection>();
                    snapshot->request=requests[index];snapshot->revision=revision;
                    const auto columns=history_->projection(requests[index].min_z,requests[index].max_z,requests[index].bounds);
                    snapshot->points.reserve(columns.size());
                    for(const auto &p:columns)snapshot->points.emplace_back(static_cast<float>(p[0]),static_cast<float>(p[1]));
                    std::lock_guard<std::mutex> lock(history_mutex_);
                    if(history_requests_[index]==requests[index])history_snapshots_[index]=std::move(snapshot);
                }
                next_projection=std::chrono::steady_clock::now()+std::chrono::seconds(1);
            }
            // All potentially slow set locks stay on background threads.
            const auto confirmed=history_->confirmedCount(),candidates=history_->candidateCount(),negative=history_->freeEvidenceCount();
            const auto source=history_->sourceStamp();
            { std::lock_guard<std::mutex> lock(history_mutex_);
              history_stats_.confirmed=confirmed;history_stats_.candidates=candidates;history_stats_.free_evidence=negative;
              history_stats_.revision=revision;history_stats_.stamp=source; }
        } catch(const std::exception &error) {
            // observe can commit earlier entries before a later allocation
            // fails. Fence every partial revision conservatively as a clear.
            const auto partial_revision=history_->revision();
            {std::lock_guard<std::mutex> lock(history_mutex_);
             history_stats_.revision=partial_revision;
             history_stats_.clear_revision=std::max(history_stats_.clear_revision,partial_revision);}
            next_projection=std::chrono::steady_clock::time_point::min();
            RCLCPP_ERROR(get_logger(),"History worker retained state after failure: %s",error.what());
        }
    }
}

void Component_Map_Bridge::publishHistoryStatus()
{
    if (!history_) return;
    if (initialized) refreshHistoryProjection(0.0);
    HistoryStats stats; {std::lock_guard<std::mutex> lock(history_mutex_);stats=history_stats_;}
    std::vector<Eigen::Vector2d> active;
    if (initialized)
        for (const auto &world : history_projection_world_)
            if ((world.array() >= map_origin.array()).all() &&
                (world.array() < (map_origin + map_size.cast<double>() * map_resolution).array()).all())
                active.push_back(world);
    std::ostringstream json;
    json << "{\"candidate_voxels\":" << stats.candidates
         << ",\"confirmed_voxels\":" << stats.confirmed
         << ",\"free_evidence_voxels\":" << stats.free_evidence
         << ",\"active_columns\":" << active.size()
         << ",\"last_hit_points\":" << stats.hits
         << ",\"last_free_points\":" << stats.frees
         << ",\"accepted_frames\":" << stats.frames
         << ",\"promoted_total\":" << stats.promoted
         << ",\"cleared_total\":" << stats.cleared
         << ",\"capacity_rejections_total\":" << stats.rejections
         << ",\"dropped_input_frames\":" << stats.dropped
         << ",\"revision\":" << stats.revision
         << ",\"source_stamp_ns\":" << stats.stamp
         << ",\"record_payload_bytes\":" << history_->recordPayloadBytes() << "}";
    std_msgs::msg::String status; status.data = json.str();
    history_status_publisher_->publish(status);
    if (history_publisher_->get_subscription_count() == 0) return;
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.reserve(active.size());
    for (const auto &world : active) cloud.push_back(pcl::PointXYZ(world.x(), world.y(), 0.2));
    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(cloud, output); output.header.frame_id = "map";
    output.header.stamp = rclcpp::Time(stats.stamp);
    history_publisher_->publish(output);
}

// 将点云世界坐标转换为二维栅格，保留原高度并按 x、y、z 排序供逐格聚合。
// 本回调直接使用输入坐标，不执行 TF 变换，输入须已与地图坐标一致。
void Component_Map_Bridge::dynamicPointCloudCallback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    if (!initialized && !config.rolling_enabled_)
    {
        RCLCPP_WARN(get_logger(), "SDF not initialized yet, skip this point cloud frame.");
        return;
    }

    if (msg->header.frame_id != "map")
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                            "Rejecting obstacle cloud outside map frame");
        return;
    }

    const int64_t source_stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    if (source_stamp_ns <= 0 ||
        (obstacle_source_received_ &&
         source_stamp_ns <= rclcpp::Time(obstacle_source_stamp_).nanoseconds()))
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                            "Rejecting zero, duplicate or out-of-order obstacle source time");
        return;
    }

    double reference_z_m;
    if (!currentHeightReference(reference_z_m))
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                            "Waiting for fresh height reference odometry; keeping the last SDF");
        return;
    }

    refreshHistoryProjection(reference_z_m);
    if (config.rolling_enabled_)
        adoptRollingSnapshot();
    if (!initialized) return;
    if (config.rolling_enabled_ && !rollingWindowCoversCurrentPosition(map_origin, map_size))
    {
        // An old window after relocalization must not advertise a fresh,
        // partially clipped 25 m observation while its replacement is built.
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                            "Waiting for rolling window covering the current local obstacle range");
        return;
    }

    time_start_preprocess = std::chrono::high_resolution_clock::now();
    // Convert ROS2 point cloud message to PCL point cloud
    pcl::PointCloud<pcl::PointXYZ> dynamic_cloud;
    if (!msg->data.empty())
    {
        pcl::fromROSMsg(*msg, dynamic_cloud);
    }
    // RCLCPP_INFO(get_logger(), "Received dynamic point cloud with %lu points", dynamic_cloud.size());

    // Step 1: World to grid coord
    std::vector<pcl::PointXYZ> sorted_points;
    sorted_points.reserve(dynamic_cloud.size());
    for (const auto &pt : dynamic_cloud.points)
    {
        // 排除高度窗口之外和非有限的点；窗口内的平面不自动声明为地面。
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) ||
            !config.obstacle_height_band_.contains(pt.z, reference_z_m))
        {
            continue;
        }
        Eigen::Vector2i pixel_coord = worldToGrid(Eigen::Vector2d(pt.x, pt.y));
        pcl::PointXYZ projected;
        projected.x = pixel_coord(0);
        projected.y = pixel_coord(1);
        projected.z = pt.z;
        sorted_points.push_back(projected);
    }

    // Step 3: Sort points by their pixel coordinates (x, y)
    std::sort(sorted_points.begin(), sorted_points.end(),
              [](const pcl::PointXYZ &a, const pcl::PointXYZ &b) -> bool
              {
                  if (a.x != b.x)
                      return a.x < b.x; // First sort by x
                  if (a.y != b.y)
                      return a.y < b.y; // Then by y if x is same
                  return a.z < b.z;     // Finally by z if x and y are same
              });

    obstacle_source_stamp_ = msg->header.stamp;
    identifyDynamicObstacles(sorted_points, reference_z_m);
    obstacle_source_received_ = true;
}

// 按高度带内的占据体素支持投影，筛除静态占据与先验空闲格后更新动态障碍物和 SDF。
// sorted_points 的 x、y 已是排序后的栅格索引，z 仍是输入点云中的高度。
inline void
Component_Map_Bridge::identifyDynamicObstacles(std::vector<pcl::PointXYZ> &sorted_points,
                                              double reference_z_m)
{
    curr_obstacles_.clear();
    curr_detected_obstacles_.clear();

    size_t point_idx = 0;
    while (point_idx < sorted_points.size())
    {
        const auto &first_pt = sorted_points[point_idx];
        Eigen::Vector2i curr_coord(first_pt.x, first_pt.y);
        if (!isInMap(curr_coord))
        {
            ++point_idx;
            continue;
        }

        g1_navigation::ColumnObstacleEvidence evidence(config.obstacle_height_band_, reference_z_m);
        evidence.add(first_pt.z);
        ++point_idx;

        while (point_idx < sorted_points.size())
        {
            const auto &pt = sorted_points[point_idx];
            Eigen::Vector2i next_coord(pt.x, pt.y);
            if (!isInMap(next_coord))
            {
                ++point_idx;
                continue;
            }
            if (next_coord != curr_coord)
            {
                break;
            }

            evidence.add(pt.z);
            ++point_idx;
        }

        // ROG 已按占据体素输出，单个桌面体素可作为障碍支持，无需地面回波。
        if (evidence.occupied())
        {
            curr_detected_obstacles_.push_back(curr_coord);
            if ((config.rolling_enabled_ || !isStaticObstacle(gridToImg(curr_coord))) && !isPriorFreeCell(curr_coord))
            {
                obstacle_[coordToId(curr_coord)] |= 2;
                // 只记录二维坐标，而不是一一映射
                curr_obstacles_.push_back(curr_coord);
            }
        }
    }

    // Confirmed world-height supports remain separate from the current cloud
    // for display. Their union is used only for SDF obstacle add/remove deltas.
    for (const auto &world : history_projection_world_)
    {
        if ((world.array() < map_origin.array()).any() ||
            (world.array() >= (map_origin + map_size.cast<double>() * map_resolution).array()).any())
            continue;
        const Eigen::Vector2i cell = worldToGrid(world);
        if (!isInMap(cell) || (!config.rolling_enabled_ && isStaticObstacle(gridToImg(cell)))) continue;
        auto &mark = obstacle_[coordToId(cell)];
        if (!(mark & 2U)) curr_obstacles_.push_back(cell);
        // Real, persistent hits take precedence over an optional prior-free mask.
        mark |= 2U;
    }

    if (initialized)
    {
        // 动态点云通常连续多帧不变。只有二维障碍集合发生实际变化时，
        // 才更新 SDF 并发送完整窗口快照，避免重复构造和传输整幅地图。
        const bool removed = removeDynamicObstacles();
        const bool added = addDynamicObstacles();

        pubTestPcd();

        // 计算：接收点云并处理完毕时间（receive -> identifyDynamicObstacles finish）
        time_end_preprocess = std::chrono::high_resolution_clock::now();
        double preprocess_ms =
            std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
                time_end_preprocess - time_start_preprocess)
                .count();

        double esdf_update_ms = 0.0;
        if (removed || added)
        {
            // 测量：ESDF 更新耗时（只测 updateSDF()）
            time_start_esdf_update_ = std::chrono::high_resolution_clock::now();
            sdfMap.updateSDF();
            time_end_esdf_update_ = std::chrono::high_resolution_clock::now();
            esdf_update_ms =
                std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
                    time_end_esdf_update_ - time_start_esdf_update_)
                    .count();
        }

        // 递推平均值公式：avg = avg + 1/(cnt+1)*(t_n - avg)
        avg_preprocess_ms =
            avg_preprocess_ms + (preprocess_ms - avg_preprocess_ms) / (compute_time_count_ + 1);
        avg_esdf_update_ms =
            avg_esdf_update_ms + (esdf_update_ms - avg_esdf_update_ms) / (compute_time_count_ + 1);

        if (config.time_logging_)
        {
            // RCLCPP_INFO(this->get_logger(), "Preprocess (process+set) time: %.3f ms", preprocess_ms);
            RCLCPP_INFO(this->get_logger(), "Avg Preprocess: %.3f ms over %lld frames",
                        avg_preprocess_ms, compute_time_count_);
            // RCLCPP_INFO(this->get_logger(), "Update ESDF time: %.3f ms", esdf_update_ms);
            RCLCPP_INFO(this->get_logger(), "Avg Update ESDF: %.3f ms over %lld frames",
                        avg_esdf_update_ms, compute_time_count_);
        }

        compute_time_count_++;
        bool sdf_corrected = false;
        if ((removed || added) && config.sdf_check_stride_ > 0 &&
            compute_time_count_ % config.sdf_check_stride_ == 0)
        {
            if (sdfMap.checkAndFixSDF())
            {
                sdf_corrected = true;
                RCLCPP_ERROR(this->get_logger(), "[checkSDF] SDF inconsistent. Fixed count: %d",
                             sdfMap.getFixCount());
            }
        }

        if (removed || added || sdf_corrected || rolling_geometry_changed_) {
            ++sdf_revision_;
            pubCustomSDFMessage(false);
            rolling_geometry_changed_ = false;
        }
        // Observe unchanged geometry without transmitting another million-cell map.
        // Consumers refresh freshness only for the revision they have received.
        sdf_interfaces::msg::SdfObservation observation;
        observation.header.frame_id = "map";
        observation.header.stamp = obstacle_source_stamp_;
        observation.revision = sdf_revision_;
        observation_publisher_->publish(observation);
        recordRollingProjection();
    }
}

// 将本帧标记位合入 SDF，保留连续占据格，并记录下一帧需要检查的动态格。
inline bool Component_Map_Bridge::addDynamicObstacles()
{
    bool changed = false;
    // 记录更新的障碍物，如果是之前存在的，setObstacle 会给障碍物次数 + 1
    last_obstacles_.clear();
    for (auto &pt : curr_obstacles_)
    {
        int id_ = pt.x() + pt.y() * map_size(0);
        if (obstacle_[id_] >= 2)
        {
            if (obstacle_[id_] == 3)
            {
                obstacle_[id_] = 1;
            }
            else
            {
                sdfMap.setObstacle(Eigen::Vector2i(pt.x(), pt.y()), true);
                obstacle_[id_] = 1;
                changed = true;
            }
            last_obstacles_.push_back(Eigen::Vector2i(pt.x(), pt.y()));
        }
    }
    return changed;
}

// 清除上帧存在且本帧未置位的动态格，连续占据格留给 addDynamicObstacles 处理。
inline bool Component_Map_Bridge::removeDynamicObstacles()
{
    bool changed = false;
    // 检查上一次更新的障碍物是否变为空闲
    for (const auto &pt : last_obstacles_)
    {
        int id_ = pt.x() + pt.y() * map_size(0);
        if (obstacle_[id_] == 1)
        {
            obstacle_[id_] = 0;
            sdfMap.setObstacle(Eigen::Vector2i(pt.x(), pt.y()), false);
            changed = true;
        }
    }
    return changed;
}

// 把静态障碍格中心发布为 map 系点云，显示高度固定为 0.1 m。
inline void Component_Map_Bridge::pubStaticImg()
{
    pcl::PointCloud<pcl::PointXYZ> static_map;
    for (auto &pt : static_obstacles_)
    {
        Eigen::Vector2d world_pos = gridToWorld(pt);
        pcl::PointXYZ pcl_point;
        pcl_point.x = world_pos.x();
        pcl_point.y = world_pos.y();
        pcl_point.z = 0.1;
        static_map.points.push_back(pcl_point);
    }
    static_map.width = static_map.points.size();
    static_map.height = 1;
    static_map.is_dense = false;
    if (!static_map.empty())
    {
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(static_map, msg);
        msg.header.stamp = this->now();
        msg.header.frame_id = "map";
        static_pub->publish(msg);
    }
}

// 把先验空闲格中心发布为 map 系点云，显示高度固定为 0.05 m。
inline void Component_Map_Bridge::pubPriorFreeMap()
{
    pcl::PointCloud<pcl::PointXYZ> prior_free_map_cloud;
    for (auto &pt : prior_free_cells_)
    {
        Eigen::Vector2d world_pos = gridToWorld(pt);
        pcl::PointXYZ pcl_point;
        pcl_point.x = world_pos.x();
        pcl_point.y = world_pos.y();
        pcl_point.z = 0.05;
        prior_free_map_cloud.points.push_back(pcl_point);
    }
    prior_free_map_cloud.width = prior_free_map_cloud.points.size();
    prior_free_map_cloud.height = 1;
    prior_free_map_cloud.is_dense = false;
    if (!prior_free_map_cloud.empty())
    {
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(prior_free_map_cloud, msg);
        msg.header.stamp = this->now();
        msg.header.frame_id = "map";
        prior_free_pub_->publish(msg);
    }
}

// 发布本帧高度窗口内的障碍格，包含随后被静态图或先验空闲图排除的格。
inline void Component_Map_Bridge::pubTestPcd()
{
    pcl::PointCloud<pcl::PointXYZ> dynamic_test;

    for (auto &pt : curr_detected_obstacles_)
    {
        Eigen::Vector2d world_pos = gridToWorld(pt);
        pcl::PointXYZ pcl_point;
        pcl_point.x = world_pos.x();
        pcl_point.y = world_pos.y();
        pcl_point.z = 0.2;
        dynamic_test.points.push_back(pcl_point);
    }
    dynamic_test.width = dynamic_test.points.size();
    dynamic_test.height = 1;
    dynamic_test.is_dense = false;
    // Publish empty observations too: an empty frame and a missing frame have
    // different meanings for temporal obstacle tracking.
    {
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(dynamic_test, msg);
        msg.header.stamp = obstacle_source_stamp_;
        msg.header.frame_id = "map";
        dynamic_publisher_->publish(msg);
    }
}

inline int Component_Map_Bridge::coordToId(const Eigen::Vector2i &coord)
{
    return coord.y() * map_size(0) + coord.x();
}

inline bool Component_Map_Bridge::isStaticObstacle(const int &idx, const int &idy)
{
    if (!isInImg(Eigen::Vector2i(idx, idy)))
    {
        return false;
    }
    return image_static.at<uchar>(image_size.y() - idy - 1, idx) < config.obstacle_threshold_;
}

inline bool Component_Map_Bridge::isStaticObstacle(const Eigen::Vector2i &id)
{
    if (!isInImg(id))
    {
        return false;
    }
    return image_static.at<uchar>(image_size.y() - id.y() - 1, id.x()) < config.obstacle_threshold_;
}

inline bool Component_Map_Bridge::isPriorFreeCell(const Eigen::Vector2i &grid_coord)
{
    if (!prior_free_valid_)
    {
        return false;
    }
    if (!isInMap(grid_coord) || prior_free_map.empty())
    {
        return false;
    }
    return prior_free_map[coordToId(grid_coord)] != 0;
}

// 打包完整 SDF、栅格尺寸、原点和分辨率；initialize_ 标记初始化消息。
inline void Component_Map_Bridge::pubCustomSDFMessage(const bool &initialize_)
{
    // 删除 loaned message 有关的部分，转为正常发送
    sdf_interfaces::msg::SdfMap sdf_msg;
    sdf_msg.initialize = initialize_;
    sdf_msg.header.frame_id = "map";
    sdf_msg.header.stamp = obstacle_source_stamp_;
    sdf_msg.revision = sdf_revision_;
    sdf_msg.map_size = ptoVec2i(map_size);
    sdf_msg.origin = ptoVec2d(map_origin);
    sdf_msg.scale = map_resolution;

    sdf_msg.sdf.resize(sdfMap.cellNum);
    for (int i = 0; i < sdfMap.cellNum; ++i)
    {
        sdf_msg.sdf[i] = static_cast<float>(sdfMap.sdf[i]);
    }

    sdf_publisher_->publish(sdf_msg);
    // RCLCPP_INFO(get_logger(), "Published SDF message. initialize: %s", initialize_ ? "true" : "false");
}

inline sdf_interfaces::msg::Vec2i Component_Map_Bridge::ptoVec2i(const Eigen::Vector2i &point)
{
    sdf_interfaces::msg::Vec2i v;
    v.x = point.x();
    v.y = point.y();
    return v;
}

inline sdf_interfaces::msg::Vec2d Component_Map_Bridge::ptoVec2d(const Eigen::Vector2d &point)
{
    sdf_interfaces::msg::Vec2d v;
    v.x = point.x();
    v.y = point.y();
    return v;
}

inline bool Component_Map_Bridge::isInImg(const Eigen::Vector2i &id)
{
    return id.x() >= 0 && id.x() < image_size.x() && id.y() >= 0 && id.y() < image_size.y();
}
