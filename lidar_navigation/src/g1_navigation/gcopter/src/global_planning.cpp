#include "gcopter/trajectory_coverage.hpp"
// 全局规划节点 global_planning_node 的入口与 GlobalPlanner 实现，Config 与类声明见
// global_planning.hpp。
// 节点订阅 SDF 栅格地图 sdf_map、里程计和目标点，由 50 ms 定时器触发规划：
// JPS 前端在栅格上搜索几何路径，JPS2DSearch::getKinoNodes 生成带时间的采样点作为初值，
// GCOPTER 后端用 L-BFGS 优化 MINCO 轨迹，结果发布为 /minco_trajectory，
// 并写入导航日志和 RViz 可视化。
#include "global_planning.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tf2/utils.h>
#include <ctime>
#include <exception>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>

namespace
{
// 创建目录 path，权限 0755。目录已经存在时也返回 true，path 为空或创建失败返回 false。
bool mkdir_if_needed(const std::string &path)
{
    if (path.empty())
    {
        return false;
    }
    if (::mkdir(path.c_str(), 0755) == 0)
    {
        return true;
    }
    struct stat st
    {
    };
    return ::stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

// 在 root 下创建本次运行的日志目录 prefix_YYYYmmdd_HHMMSS，时间为本地时间，返回目录路径。
// root 不存在时先创建一层。
std::string make_session_dir(const std::string &root, const std::string &prefix)
{
    mkdir_if_needed(root);
    std::time_t now = std::time(nullptr);
    std::tm tm{};
    localtime_r(&now, &tm);
    std::ostringstream ss;
    ss << root << "/" << prefix << "_" << std::put_time(&tm, "%Y%m%d_%H%M%S");
    mkdir_if_needed(ss.str());
    return ss.str();
}

// 按文件名追加写入文本行的简易日志器。文件在首次写入时以追加模式打开，
// 写入后每隔 1 s 刷新一次所有已打开的文件。未启用时 write 不做任何事。
class SimpleFileLogger
{
  public:
    // enable 为 false 时保持关闭。启用时在 root 下创建会话目录，root 为空则使用默认目录名。
    void init(bool enable, const std::string &root, const std::string &prefix)
    {
        enabled_ = enable;
        if (!enabled_)
        {
            return;
        }
        dir_ = make_session_dir(root.empty() ? "sentry_logs" : root, prefix);
    }

    bool enabled() const
    {
        return enabled_;
    }
    const std::string &dir() const
    {
        return dir_;
    }

    // 向会话目录下的 file 追加一行 line，并按需刷新。
    void write(const std::string &file, const std::string &line)
    {
        if (!enabled_)
        {
            return;
        }
        auto &stream = files_[file];
        if (!stream.is_open())
        {
            stream.open((dir_ + "/" + file).c_str(), std::ios::out | std::ios::app);
        }
        if (stream.is_open())
        {
            stream << line << '\n';
        }
        const auto now_ms =
            static_cast<int64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count());
        if (now_ms - last_flush_ms_ >= 1000)
        {
            flush();
            last_flush_ms_ = now_ms;
        }
    }

    void flush()
    {
        for (auto &entry : files_)
        {
            if (entry.second.is_open())
            {
                entry.second.flush();
            }
        }
    }

  private:
    bool enabled_ = true;
    std::string dir_;
    int64_t last_flush_ms_ = 0;
    std::map<std::string, std::ofstream> files_;
};

// 导航日志器，写入 status.jsonl、odom.csv、goal.jsonl、plan.jsonl、trajectory.jsonl。
SimpleFileLogger g_nav_logger;
// 里程计日志上次写入的 steady_clock 时刻，以及最小写入间隔，单位 ms。
// 间隔来自参数 log.odom_period_ms，默认 200。
int64_t g_last_odom_log_ms = 0;
int64_t g_odom_log_period_ms = 200;

// 生成一行 JSON 日志的开头 {"t":<秒>，保留 6 位小数，不含结尾花括号，
// 由调用方继续追加字段并补上 }。
std::string json_time_prefix(const rclcpp::Time &now)
{
    std::ostringstream ss;
    ss << "{\"t\":" << std::fixed << std::setprecision(6) << now.seconds();
    return ss.str();
}

// 解析资源文件路径。空串和以 / 开头的绝对路径原样返回。
// package://包名/相对路径 换算为该包 share 目录下的路径，其他相对路径按 default_package
// 的 share 目录解析。包找不到或 package:// 后缺少相对路径时返回原路径。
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

// 由 map 坐标系下的速度方向计算机体 yaw，单位 rad，使 g1_base_link 的 x 轴
// 指向运动切线，y 轴保持左手侧方向。速度模长平方小于 1e-8 时返回 fallback_yaw。
double trajectoryYawToBodyYaw(const Eigen::Vector2d &velocity, double fallback_yaw)
{
    if (velocity.squaredNorm() < 1e-8)
    {
        return fallback_yaw;
    }
    return std::atan2(velocity.y(), velocity.x());
}
}

// 构造全局规划器：初始化导航日志，创建订阅、发布和 50 ms 规划定时器，加载穿洞掩码和
// 方向通行限制掩码。tbb 并行度限制为 4 个线程。
// 订阅：目标话题 config.targetTopic，/force_replan，里程计话题 config.odomTopic，sdf_map。
// 发布：/esdf_map，/minco_trajectory，以及 is_plan_from_ego_pose 为假且 publish_trajectory_odom
// 为真时的 /Odometry_to_base_link。
GlobalPlanner::GlobalPlanner(const Config &conf, rclcpp::Node::SharedPtr &node_)
    : config(conf), node(node_), mapInitialized(false), visualizer(node),
      tbb_thread_limit(tbb::global_control::max_allowed_parallelism, 4)
{
    fusion_mode_ = node->declare_parameter("fusion_mode", false);
    if (fusion_mode_)
    {
        fusion_group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions options;
        options.callback_group = fusion_group_;
        fusion_goal_sub_ = node->create_subscription<plan_interfaces::msg::NavigationGoal>(
            "/g1/navigation/goal", rclcpp::QoS(1).reliable(),
            [this](plan_interfaces::msg::NavigationGoal::ConstSharedPtr msg) { navigationGoal(*msg); }, options);
        fusion_control_sub_ = node->create_subscription<plan_interfaces::msg::NavigationControl>(
            "/g1/navigation/control", rclcpp::QoS(1).reliable().transient_local(),
            [this](plan_interfaces::msg::NavigationControl::ConstSharedPtr msg) { navigationControl(*msg); }, options);
        fusion_event_pub_ = node->create_publisher<plan_interfaces::msg::NavigationEvent>("/g1/navigation/events", 20);
        fusion_event_sub_ = node->create_subscription<plan_interfaces::msg::NavigationEvent>(
            "/g1/navigation/events", 20,
            [this](plan_interfaces::msg::NavigationEvent::ConstSharedPtr msg) {
                if (msg->state != "reached") return;
                std::lock_guard<std::mutex> lock(fusion_mutex_);
                if (msg->goal_id == fusion_goal_.goal_id) fusion_completed_ = true;
            }, options);
    }
    // 日志参数 log.enable、log.dir、log.odom_period_ms 直接声明在节点命名空间下
    node->declare_parameter("log.enable", true);
    node->declare_parameter("log.dir", std::string("sentry_logs"));
    node->declare_parameter("log.odom_period_ms", 200);
    g_odom_log_period_ms = node->get_parameter("log.odom_period_ms").as_int();
    g_nav_logger.init(node->get_parameter("log.enable").as_bool(),
                      node->get_parameter("log.dir").as_string(), "navigation");
    if (g_nav_logger.enabled())
    {
        RCLCPP_INFO(node->get_logger(), "Navigation logs: %s", g_nav_logger.dir().c_str());
        g_nav_logger.write("status.jsonl", json_time_prefix(node->now()) + ",\"event\":\"start\"}");
        g_nav_logger.write("odom.csv", "t,x,y,z,vx,vy,frame_id");
    }

    // 目标只保留最新一条；里程计使用传感器数据 QoS
    rcl_interfaces::msg::ParameterDescriptor queue_descriptor;
    queue_descriptor.description = "Use the sole waypoint queue's generation-tagged internal goals; startup only.";
    queue_enabled_ = node->declare_parameter("queue.enabled", false, queue_descriptor);
    if (fusion_mode_ && queue_enabled_)
        throw std::invalid_argument("fusion_mode and queue.enabled are mutually exclusive");
    if (queue_enabled_)
        queue_sub_ = node->create_subscription<plan_interfaces::msg::NavigationGoal>(
            "/g1/navigation/active_goal", rclcpp::QoS(1).reliable().transient_local(),
            std::bind(&GlobalPlanner::queueGoal, this, std::placeholders::_1));
    else if (!fusion_mode_)
        targetSub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
            config.targetTopic, 1,
            std::bind(&GlobalPlanner::targetCallBack, this, std::placeholders::_1));
    preview_service_ = node->create_service<plan_interfaces::srv::PreviewNavigationSegment>(
        "/g1/navigation/preview_segment",
        std::bind(&GlobalPlanner::previewSegment, this, std::placeholders::_1, std::placeholders::_2));

    forceReplanSub = node->create_subscription<std_msgs::msg::Empty>(
        "/force_replan", 10,
        std::bind(&GlobalPlanner::forceReplanCallBack, this, std::placeholders::_1));

    odomSub = node->create_subscription<nav_msgs::msg::Odometry>(
        config.odomTopic, rclcpp::SensorDataQoS(),
        std::bind(&GlobalPlanner::odomCallBack, this, std::placeholders::_1));

    // Keep the latest complete display map for a view opened after geometry
    // stopped changing; demand-driven console subscriptions may start later.
    pub_esdf = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/esdf_map", rclcpp::QoS(1).reliable().transient_local());

    traj_pub =
        node->create_publisher<plan_interfaces::msg::MincoTrajectory>("/minco_trajectory", 20);
    if (!config.is_plan_from_ego_pose && config.publish_trajectory_odom)
    {
        trajectory_odom_pub = node->create_publisher<nav_msgs::msg::Odometry>(
            "/Odometry_to_base_link", rclcpp::SensorDataQoS());
        RCLCPP_INFO(node->get_logger(),
                    "Trajectory odom publisher enabled on /Odometry_to_base_link");
    }

    timer_ = node->create_wall_timer(std::chrono::milliseconds(50),
                                     std::bind(&GlobalPlanner::FSMCallBack_Timer, this));

    // SDF 使用 reliable + transient-local，重启规划器也能获取最近快照。KeepLast(1)
    // 限制待处理地图数量，避免完整地图在规划器侧积压。
    rclcpp::QoS qos_profile(rclcpp::KeepLast(1));
    qos_profile.reliable();
    qos_profile.transient_local();
    subscription_ = node->create_subscription<sdf_interfaces::msg::SdfMap>(
        "sdf_map", qos_profile,
        [this](sdf_interfaces::msg::SdfMap::SharedPtr msg)
        {
            this->mapCallBack(msg);
        });

    // 穿洞掩码图加载失败时只告警，此后 crossHoleChecker 不就绪，发布的穿洞区间为空
    if (config.cross_hole.enable)
    {
        CrossHoleCheckerConfig cross_hole_config = config.cross_hole;
        cross_hole_config.image_path = resolvePackagePath(cross_hole_config.image_path, "gcopter");
        if (crossHoleChecker.initialize(cross_hole_config))
        {
            RCLCPP_INFO(node->get_logger(), "[cross_hole] Loaded mask: %s",
                        cross_hole_config.image_path.c_str());
        }
        else
        {
            RCLCPP_WARN(node->get_logger(), "[cross_hole] Enabled but failed to load mask: %s",
                        cross_hole_config.image_path.c_str());
        }
    }

    // 方向通行限制：先解析四张掩码图路径并加载，栅格化要等收到 initialize 的 sdf_map 后，
    // 见 mapCallBack。没有加载成功的掩码时不限制方向
    if (config.directional_access.enable)
    {
        DirectionalAccessMapConfig directional_config = config.directional_access;
        if (!directional_config.block_up_image_path.empty())
            directional_config.block_up_image_path =
                resolvePackagePath(directional_config.block_up_image_path, "gcopter");
        if (!directional_config.block_down_image_path.empty())
            directional_config.block_down_image_path =
                resolvePackagePath(directional_config.block_down_image_path, "gcopter");
        if (!directional_config.block_left_image_path.empty())
            directional_config.block_left_image_path =
                resolvePackagePath(directional_config.block_left_image_path, "gcopter");
        if (!directional_config.block_right_image_path.empty())
            directional_config.block_right_image_path =
                resolvePackagePath(directional_config.block_right_image_path, "gcopter");

        directionalAccessMap.initialize(directional_config);
        if (directionalAccessMap.loadedLayerCount() > 0)
        {
            RCLCPP_INFO(node->get_logger(),
                        "[directional_access] Loaded %d direction mask layer(s).",
                        directionalAccessMap.loadedLayerCount());
        }
        else
        {
            RCLCPP_WARN(
                node->get_logger(),
                "[directional_access] Enabled but no mask layer was loaded; using unrestricted directions.");
        }
    }
}

// 里程计回调：保存最新里程计 odom。每隔 log.odom_period_ms 毫秒向 odom.csv 写一行
// t,x,y,z,vx,vy,frame_id，位置取自 pose，vx、vy 取自 twist 线速度。
void GlobalPlanner::odomCallBack(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    const auto &orientation = msg->pose.pose.orientation;
    const Eigen::Quaterniond quaternion(orientation.w, orientation.x, orientation.y, orientation.z);
    if (msg->header.frame_id != "map" || msg->child_frame_id.empty() ||
        !std::isfinite(msg->pose.pose.position.x) || !std::isfinite(msg->pose.pose.position.y) ||
        !quaternion.coeffs().allFinite() || quaternion.norm() < 1e-8)
    {
        RCLCPP_WARN(node->get_logger(), "Rejecting odometry with invalid frame, pose or orientation");
        return;
    }
    odomInitialized = true;
    odom = *msg;
    const int64_t now_ms =
        static_cast<int64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now().time_since_epoch())
                                 .count());
    if (now_ms - g_last_odom_log_ms >= g_odom_log_period_ms)
    {
        std::ostringstream log;
        log << std::fixed << std::setprecision(6) << node->now().seconds() << ","
            << msg->pose.pose.position.x << "," << msg->pose.pose.position.y << ","
            << msg->pose.pose.position.z << "," << msg->twist.twist.linear.x << ","
            << msg->twist.twist.linear.y << "," << msg->header.frame_id;
        g_nav_logger.write("odom.csv", log.str());
        g_last_odom_log_ms = now_ms;
    }
}

// SDF 地图回调：把消息写入 sdfMap，失败时报错并丢弃。
// 每条完整 SDF 消息均带地图尺寸、原点和分辨率。首次收到有效消息即可初始化；
// 几何变化时才重建方向禁行表。map_bridge 的后续完整快照可标为 initialize=false。
// 每条成功接收的消息之后都会发布 ESDF 可视化。
void GlobalPlanner::mapCallBack(const sdf_interfaces::msg::SdfMap::SharedPtr msg)
{
    if (!msg)
    {
        RCLCPP_ERROR(node->get_logger(), "[sdf_map] Null SDF message");
        return;
    }
    const bool geometry_changed = !mapInitialized ||
        sdfMap.mapSize.x() != msg->map_size.x || sdfMap.mapSize.y() != msg->map_size.y ||
        sdfMap.origin.x() != msg->origin.x || sdfMap.origin.y() != msg->origin.y ||
        sdfMap.scale != msg->scale;
    if (!sdfMap.initFromMsg(msg))
    {
        RCLCPP_ERROR(node->get_logger(), "[sdf_map] Rejected invalid SDF message");
        return;
    }

    if (geometry_changed)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "[sdf_map] Planner's sdf_map initialized. mapSize: (%d, %d), origin: (%.3f, %.3f), scale: %.3f",
            sdfMap.mapSize(0), sdfMap.mapSize(1), sdfMap.origin(0), sdfMap.origin(1), sdfMap.scale);

        config.voxelWidth = sdfMap.getScale();
        if (config.directional_access.enable && directionalAccessMap.loadedLayerCount() > 0)
        {
            if (directionalAccessMap.buildForGrid(sdfMap))
            {
                RCLCPP_INFO(
                    node->get_logger(),
                    "[directional_access] Built direction masks for grid %dx%d with %d topology event cells.",
                    sdfMap.mapSize(0), sdfMap.mapSize(1),
                    directionalAccessMap.directionalEventCount());
            }
            else
            {
                RCLCPP_WARN(node->get_logger(),
                            "[directional_access] Direction masks are not active for this grid.");
            }
        }
        mapInitialized = true;
    }
    map_revision_ = msg->revision;
    publishESDF();
}

// 目标点回调使用 map 中的 x、y 和终端 yaw，单位分别为 m、rad，地图未初始化时忽略。
// 接受新目标后才更新 startGoal；重复目标不能清空正在使用的起终点。
// is_plan_from_ego_pose 为真：起点取当前里程计位置，终点取目标。里程计未就绪时拒绝，
//   与上一个目标距离小于 0.1 m 时视为重复并忽略，其余情况得到 {里程计位置, 目标}
//   并置 goal_changed。
// is_plan_from_ego_pose 为假：目标依次存入 startGoal，第一个点为起点，第二个点为终点，
//   凑满两个点后置 goal_changed，只有一个点时等待第二个点。
// 每个分支都向 goal.jsonl 写事件记录，起终点同时发布到 RViz。
void GlobalPlanner::targetCallBack(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    const auto &orientation = msg->pose.orientation;
    const double quaternion_norm = std::sqrt(
        orientation.x * orientation.x + orientation.y * orientation.y +
        orientation.z * orientation.z + orientation.w * orientation.w);
    if (msg->header.frame_id != "map" || !std::isfinite(msg->pose.position.x) ||
        !std::isfinite(msg->pose.position.y) || !std::isfinite(quaternion_norm) ||
        quaternion_norm < 1e-9)
    {
        RCLCPP_WARN(node->get_logger(),
                    "Navigation target must contain finite XY and a valid orientation in map frame");
        return;
    }
    // 写一条目标事件日志，ignored 为真表示该目标未触发规划
    auto log_goal = [&](const char *event, const Eigen::Vector2d &goal, bool ignored)
    {
        std::ostringstream log;
        log << json_time_prefix(node->now()) << ",\"event\":\"" << event << "\""
            << ",\"goal_x\":" << goal.x() << ",\"goal_y\":" << goal.y()
            << ",\"odom_initialized\":" << (odomInitialized ? 1 : 0)
            << ",\"odom_x\":" << odom.pose.pose.position.x
            << ",\"odom_y\":" << odom.pose.pose.position.y << ",\"ignored\":" << (ignored ? 1 : 0)
            << "}";
        g_nav_logger.write("goal.jsonl", log.str());
    };

    if (mapInitialized)
    {
        const Eigen::Vector2d goal(msg->pose.position.x, msg->pose.position.y);
        const double target_yaw = tf2::getYaw(orientation);
        if (!std::isfinite(target_yaw))
        {
            RCLCPP_WARN(node->get_logger(), "Navigation target yaw is not finite");
            return;
        }
        log_goal("goal_received", goal, false);

        if (config.is_plan_from_ego_pose)
        {
            if (!odomInitialized)
            {
                RCLCPP_ERROR(node->get_logger(), "Odom Not Initialized !!!");
                log_goal("goal_rejected_no_odom", goal, true);
                return;
            }
            if (goalInitialized)
            {
                const double yaw_delta = std::atan2(std::sin(target_yaw - last_goal_yaw),
                                                    std::cos(target_yaw - last_goal_yaw));
                if ((last_goal - goal).norm() < 0.1 && std::abs(yaw_delta) < 1e-3)
                {
                    log_goal("goal_ignored_repeat", goal, true);
                    return;
                }
                last_goal = goal;
                last_goal_yaw = target_yaw;
            }
            else
            {
                last_goal = goal;
                last_goal_yaw = target_yaw;
                goalInitialized = true;
            }
            goal_yaw = target_yaw;
            const Eigen::Vector2d ego_pose(odom.pose.pose.position.x, odom.pose.pose.position.y);
            startGoal.clear();
            // if (sdfMap.getDistWithGradBilinear(ego_pose.head(2)) >= config.jps_safe_dis && sdfMap.getDistWithGradBilinear(goal.head(2)) >= config.jps_safe_dis)
            // {
            visualizer.visualizeStartGoal(ego_pose, 0.25, startGoal.size());
            startGoal.emplace_back(ego_pose);
            visualizer.visualizeStartGoal(goal, 0.25, startGoal.size());
            startGoal.emplace_back(goal);
            goal_changed = true;
            // }
            // else
            // {
            //     RCLCPP_WARN(node->get_logger(), "Infeasible Position Selected !!!\n");
            // }
        }
        else
        {
            if (startGoal.size() >= 2) startGoal.clear();
            goal_yaw = target_yaw;
            // if (sdfMap.getDistWithGradBilinear(goal.head(2)) >= config.jps_safe_dis)
            // {
            visualizer.visualizeStartGoal(goal, 0.25, startGoal.size());
            startGoal.emplace_back(goal);
            if (startGoal.size() == 2)
            {
                goal_changed = true;
            }
            else
            {
                log_goal("goal_waiting_for_start_pair", goal, true);
                return;
            }
            // }
            // else
            // {
            //     RCLCPP_WARN(node->get_logger(), "Infeasible Position Selected !!!\n");
            // }
        }
    }
}


// Queue is the sole internal command owner. A new generation resets old planner
// state even when its pose equals the previous target, including cancellation.
void GlobalPlanner::queueGoal(const plan_interfaces::msg::NavigationGoal::SharedPtr msg)
{
    if (!queue_identity_gate_.accept(msg->session_id, msg->generation,
            msg->header.stamp.sec, msg->header.stamp.nanosec, node->now().nanoseconds())) return;
    navigation_session_ = msg->session_id;
    navigation_generation_ = msg->generation;
    have_plan = false; goal_changed = false; goalInitialized = false;
    startGoal.clear(); pending_queue_goal_ = false;
    if (!msg->active) return;
    queued_pose_.header = msg->header; queued_pose_.pose = msg->pose;
    pending_queue_goal_ = true;
}

// Advisory only: local JPS state and an immutable map copy, no MINCO publication
// and no mutation of the active target, trajectory or replan state machine.
void GlobalPlanner::previewSegment(
    const std::shared_ptr<plan_interfaces::srv::PreviewNavigationSegment::Request> request,
    std::shared_ptr<plan_interfaces::srv::PreviewNavigationSegment::Response> response)
{
    response->accepted = false;
    if (!mapInitialized) { response->reason = "map_unavailable"; return; }
    const Eigen::Vector2d start(request->start.x, request->start.y), goal(request->goal.x, request->goal.y);
    if (!start.allFinite() || !goal.allFinite()) { response->reason = "invalid_endpoint"; return; }
    const gcopter::EndpointOptimizationLimits limits{config.jps_safe_dis,
        config.endpoint_optimize_max_distance, config.endpoint_optimize_max_expanded_cells};
    const auto endpoint = gcopter::optimizeEndpoint(sdfMap, goal, limits);
    if (!endpoint.success()) { response->reason = "goal_endpoint_rejected"; return; }
    auto snapshot = std::make_shared<sdf_map::SDFMap>(sdfMap);
    JPS::JPS2DSearch search(snapshot, config.jps_safe_dis);
    search.setOmniMode(config.is_omni); search.setDirectionalAccessMap(&directionalAccessMap);
    std::vector<Eigen::Vector2d> route;
    if (!JPS_FrontSearch(search, start, endpoint.point, route) || route.size() > 50000) {
        response->reason = "preview_route_unavailable"; return;
    }
    auto &preview = response->preview;
    preview.map_revision = map_revision_;
    preview.map_width = sdfMap.mapSize.x(); preview.map_height = sdfMap.mapSize.y();
    preview.origin_x = sdfMap.origin.x(); preview.origin_y = sdfMap.origin.y(); preview.resolution = sdfMap.scale;
    for (const auto &point : route) { geometry_msgs::msg::Point p; p.x=point.x();p.y=point.y();preview.points.push_back(p); }
    response->accepted = true; response->reason = "advisory_preview";
}

// 强制重规划回调：置 goal_changed，下一个定时周期按 TOTAL_REPLAN 重新规划。
void GlobalPlanner::forceReplanCallBack(const std_msgs::msg::Empty::SharedPtr /*msg*/)
{
    if (startGoal.size() == 2) goal_changed = true;
}

// 把 sdfMap 转为 OccupancyGrid 发布到 /esdf_map，供 RViz 查看。
// 帧为 map，分辨率和原点取自 sdfMap，原点无旋转。每个栅格的 SDF 值先限制到
// [0, 1] m，再线性映射为 int8：SDF 为 0 对应 91，SDF 为 1 m 对应 1。
void GlobalPlanner::publishESDF()
{
    nav_msgs::msg::OccupancyGrid grid_map;
    grid_map.header.frame_id = "map";
    grid_map.header.stamp = node->now(); // 使用当前时间戳
    grid_map.info.resolution = sdfMap.scale;
    grid_map.info.width = sdfMap.mapSize(0);
    grid_map.info.height = sdfMap.mapSize(1);
    grid_map.info.origin.position.x = sdfMap.origin.x();
    grid_map.info.origin.position.y = sdfMap.origin.y();
    grid_map.info.origin.position.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0, 0, 0);
    grid_map.info.origin.orientation = tf2::toMsg(q);

    grid_map.data.resize(sdfMap.cellNum);
    // 定义 SDF 最小值和最大值
    const double min_dist = 0.0;
    const double max_dist = 1.0;
    for (int i = 0; i < sdfMap.cellNum; i++)
    {
        // double d = std::abs(sdfMap.sdf_[i] - sdfMap.sdf[i]);
        double d = sdfMap.sdf[i];
        // 将 d 限制在 [min_dist, max_dist] 区间内
        double clamped = std::max(min_dist, std::min(d, max_dist));
        // 反向线性映射：min_dist 对应 91，max_dist 对应 1
        double mapped = -((clamped - min_dist) / (max_dist - min_dist)) * 90.0 + 91;
        grid_map.data[i] = static_cast<int8_t>(std::round(mapped));
    }
    pub_esdf->publish(grid_map);
}

// 校验 traj_params 并发布 MincoTrajectory 消息，帧为 map，位置单位 m，时间单位 s。
// traj_params.points 是 2 x (pieceNum - 1) 的中间点，times 有 pieceNum 个分段时长，
// 数量不符时记录错误日志并放弃发布。
// 消息内容：首末端的位置、速度、加速度 x、y 分量，目标终端 yaw，中间点（z 固定为 0.3），分段时长，
// 每个中间点是否宽敞（0 或 1），以及穿洞区间的各时间字段。
void GlobalPlanner::publishMincoTrajectory(const MincoTraj_Params &traj_params)
{
    // points 是 2 x (pieceNum - 1) 矩阵，元素总数应为 (pieceNum - 1) * 2
    if (traj_params.points.size() != static_cast<size_t>(traj_params.pieceNum - 1) * 2)
    {
        RCLCPP_ERROR(node->get_logger(),
                     "Dimension error: points size (%zu) != (pieceNum - 1) * 2 (%d)",
                     traj_params.points.size(), 3 * (traj_params.pieceNum - 1));
        g_nav_logger.write("trajectory.jsonl",
                           json_time_prefix(node->now()) +
                               ",\"event\":\"trajectory_rejected\",\"reason\":\"points_size\"}");
        return;
    }
    // 检查times数量是否为 pieceN
    if (traj_params.times.size() != static_cast<size_t>(traj_params.pieceNum))
    {
        RCLCPP_ERROR(node->get_logger(), "Dimension error: times size (%zu) != pieceNum (%d)",
                     traj_params.times.size(), traj_params.pieceNum);
        g_nav_logger.write("trajectory.jsonl",
                           json_time_prefix(node->now()) +
                               ",\"event\":\"trajectory_rejected\",\"reason\":\"times_size\"}");
        return;
    }

    // 构造自定义消息
    plan_interfaces::msg::MincoTrajectory msg;
    msg.header.stamp = node->now();
    msg.header.frame_id = "map";
    msg.terminal_yaw = goal_yaw;
    msg.has_terminal_yaw = !fusion_mode_ || fusion_goal_.has_yaw;
    if (fusion_mode_) {
        msg.map_session_id = fusion_goal_.map_session_id;
        msg.goal_id = fusion_goal_.goal_id;
        msg.generation = fusion_goal_.generation;
        msg.control_epoch = fusion_goal_.control_epoch;
    }
    msg.navigation_session = navigation_session_;
    msg.navigation_generation = navigation_generation_;

    // 填充头部 pva 参数
    for (int i = 0; i < 2; i++)
    {
        msg.head_position[i] = traj_params.headPVA(i, 0);
        msg.head_velocity[i] = traj_params.headPVA(i, 1);
        msg.head_acceleration[i] = traj_params.headPVA(i, 2);
        msg.tail_position[i] = traj_params.tailPVA(i, 0);
        msg.tail_velocity[i] = traj_params.tailPVA(i, 1);
        msg.tail_acceleration[i] = traj_params.tailPVA(i, 2);
    }

    msg.piece_n = traj_params.pieceNum;
    // times和points预留内存
    msg.points.reserve(traj_params.pieceNum - 1);
    msg.is_point_spacious.reserve(traj_params.pieceNum - 1);
    msg.times.reserve(traj_params.pieceNum);
    // 遍历 points 数组
    for (size_t i = 0; i < traj_params.points.cols(); i++)
    {
        geometry_msgs::msg::Point point;
        point.x = traj_params.points(0, i);
        point.y = traj_params.points(1, i);
        point.z = 0.3;
        msg.points.push_back(point);
    }
    // 遍历 times 数组
    for (size_t i = 0; i < traj_params.times.size(); i++)
    {
        msg.times.push_back(traj_params.times[i]);
    }
    // 遍历 is_point_spacious 数组
    std::cout << "size 214: " << traj_params.is_point_spacious.size() << std::endl;
    for (size_t i = 0; i < traj_params.is_point_spacious.rows(); i++)
    {
        if (traj_params.is_point_spacious(i))
        {
            msg.is_point_spacious.push_back(1);
        }
        else
        {
            msg.is_point_spacious.push_back(0);
        }
    }

    // 穿洞区间按字段拆分为并列数组，时间相对轨迹起点，单位 s
    msg.cross_hole_enter_times.reserve(traj_params.cross_hole_intervals.size());
    msg.cross_hole_exit_times.reserve(traj_params.cross_hole_intervals.size());
    msg.cross_hole_active_start_times.reserve(traj_params.cross_hole_intervals.size());
    msg.cross_hole_active_end_times.reserve(traj_params.cross_hole_intervals.size());
    msg.cross_hole_black_pixel_counts.reserve(traj_params.cross_hole_intervals.size());
    for (const auto &interval : traj_params.cross_hole_intervals)
    {
        msg.cross_hole_enter_times.push_back(interval.enter_time);
        msg.cross_hole_exit_times.push_back(interval.exit_time);
        msg.cross_hole_active_start_times.push_back(interval.active_start_time);
        msg.cross_hole_active_end_times.push_back(interval.active_end_time);
        msg.cross_hole_black_pixel_counts.push_back(interval.black_pixel_count);
    }

    // 发布后写 trajectory_pub 日志，duration 为各分段时长之和
    if (fusion_mode_) {
        std::lock_guard<std::mutex> lock(fusion_mutex_);
        if (!fusion_control_enabled_) return;
        traj_pub->publish(msg);
        fusion_path_goal_id_ = fusion_goal_.goal_id;
        // Success belongs to the fenced publication, not a later freshness check.
        fusion_plan_succeeded_ = true;
    } else {
        traj_pub->publish(msg);
    }
    double total_time = 0.0;
    for (const auto &time : msg.times)
    {
        total_time += time;
    }
    std::ostringstream log;
    log << json_time_prefix(node->now()) << ",\"event\":\"trajectory_pub\""
        << ",\"piece_n\":" << msg.piece_n << ",\"head_x\":" << msg.head_position[0]
        << ",\"head_y\":" << msg.head_position[1] << ",\"tail_x\":" << msg.tail_position[0]
        << ",\"tail_y\":" << msg.tail_position[1] << ",\"via_count\":" << msg.points.size()
        << ",\"duration\":" << total_time
        << ",\"cross_hole_count\":" << msg.cross_hole_enter_times.size() << "}";
    g_nav_logger.write("trajectory.jsonl", log.str());
    // RCLCPP_INFO(node->get_logger(), "Published MincoTrajectory message.");
}

// 用 source_traj 在 elapsed_time 时刻的状态填充里程计消息，成功返回 true。
// elapsed_time 自轨迹生成起算，单位 s，限制在 [0, 总时长] 内。
// 轨迹为空，或该时刻的位置、速度、加速度含非有限值时返回 false。
// 位姿在 map 坐标系，child_frame 为 base_link，z 为 0。yaw 由速度方向得到，
// 速度接近 0 时沿用上一次的 trajectory_odom_yaw。
// 线速度是 map 系速度旋转 -yaw 后的机体系速度，角速度 z 为速度方向的转动率
// (vx * ay - vy * ax) / |v|^2，速度模长平方不大于 1e-8 时为 0。
bool GlobalPlanner::fillTrajectoryOdom(const Trajectory<5, 2> &source_traj, double elapsed_time,
                                       nav_msgs::msg::Odometry &odom_msg)
{
    if (source_traj.getPieceNum() <= 0)
    {
        return false;
    }

    const double total_duration = source_traj.getTotalDuration();
    const double sample_time = std::clamp(elapsed_time, 0.0, total_duration);
    const Eigen::Vector2d pos = source_traj.getPos(sample_time);
    const Eigen::Vector2d vel = source_traj.getVel(sample_time);
    const Eigen::Vector2d acc = source_traj.getAcc(sample_time);

    if (!pos.allFinite() || !vel.allFinite() || !acc.allFinite())
    {
        return false;
    }

    const double yaw = trajectoryYawToBodyYaw(vel, trajectory_odom_yaw);
    trajectory_odom_yaw = yaw;

    double yaw_rate = 0.0;
    const double speed_sq = vel.squaredNorm();
    if (speed_sq > 1e-8)
    {
        yaw_rate = (vel.x() * acc.y() - vel.y() * acc.x()) / speed_sq;
    }

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);

    odom_msg.header.stamp = node->now();
    odom_msg.header.frame_id = "map";
    odom_msg.child_frame_id = "base_link";
    odom_msg.pose.pose.position.x = pos.x();
    odom_msg.pose.pose.position.y = pos.y();
    odom_msg.pose.pose.position.z = 0.0;
    odom_msg.pose.pose.orientation = tf2::toMsg(q);

    odom_msg.twist.twist.linear.x = vel.x() * std::cos(yaw) + vel.y() * std::sin(yaw);
    odom_msg.twist.twist.linear.y = -vel.x() * std::sin(yaw) + vel.y() * std::cos(yaw);
    odom_msg.twist.twist.linear.z = 0.0;
    odom_msg.twist.twist.angular.x = 0.0;
    odom_msg.twist.twist.angular.y = 0.0;
    odom_msg.twist.twist.angular.z = yaw_rate;
    return true;
}

// 在 elapsed_time 时刻用 traj_real_world 的状态发布 /Odometry_to_base_link。
// is_plan_from_ego_pose 为真、publish_trajectory_odom 为假或发布器未创建时不发布。
void GlobalPlanner::publishTrajectoryOdom(double elapsed_time)
{
    if (config.is_plan_from_ego_pose || !config.publish_trajectory_odom || !trajectory_odom_pub)
    {
        return;
    }

    nav_msgs::msg::Odometry traj_odom;
    if (!fillTrajectoryOdom(traj_real_world, elapsed_time, traj_odom))
    {
        return;
    }

    trajectory_odom_pub->publish(traj_odom);
}

// JPS 前端搜索：先对起点做端点优化，再用 jps_search 在栅格上规划路径，结果写入 route。
// start 与 goal 位于 map 坐标系，单位 m。起点所在栅格不满足 jps_safe_dis 时，
// optimizeEndpoint 在 endpoint_optimize_max_distance 和 endpoint_optimize_max_expanded_cells
// 限制内寻找替代起点。找不到替代起点，或 JPS 无路径时返回 false。
// 起点被移动时，route 前面依次补上原起点和逃逸栅格路径，使路径从原起点连续出发，
// 栅格索引按 origin + 索引 * scale 换算为坐标，相邻重复点只保留一个。
bool GlobalPlanner::JPS_FrontSearch(JPS::JPS2DSearch &jps_search, const Eigen::Vector2d &start,
                                    const Eigen::Vector2d &goal,
                                    std::vector<Eigen::Vector2d> &route)
{
    const gcopter::EndpointOptimizationLimits limits{config.jps_safe_dis,
                                                     config.endpoint_optimize_max_distance,
                                                     config.endpoint_optimize_max_expanded_cells};
    const gcopter::EndpointOptimizationResult start_result =
        gcopter::optimizeEndpoint(sdfMap, start, limits);
    if (!start_result.success())
    {
        RCLCPP_ERROR(node->get_logger(),
                     "Start endpoint optimization failed: reason=%s, clearance=%.3f, expanded=%d",
                     gcopter::endpointOptimizationStatusName(start_result.status),
                     start_result.original_clearance, start_result.expanded_cells);
        {
            std::ostringstream log;
            log << json_time_prefix(node->now()) << ",\"event\":\"endpoint_optimization\""
                << ",\"endpoint\":\"start\"" << ",\"status\":\""
                << gcopter::endpointOptimizationStatusName(start_result.status) << "\""
                << ",\"clearance\":" << start_result.original_clearance
                << ",\"expanded\":" << start_result.expanded_cells << ",\"ok\":0}";
            g_nav_logger.write("plan.jsonl", log.str());
        }
        return false;
    }
    if (start_result.changed())
    {
        RCLCPP_WARN(node->get_logger(),
                    "Start endpoint optimized: (%.3f, %.3f) -> (%.3f, %.3f), "
                    "clearance %.3f -> %.3f, travel=%.3f, expanded=%d",
                    start.x(), start.y(), start_result.point.x(), start_result.point.y(),
                    start_result.original_clearance, start_result.optimized_clearance,
                    start_result.travel_distance, start_result.expanded_cells);
        {
            std::ostringstream log;
            log << json_time_prefix(node->now()) << ",\"event\":\"endpoint_optimization\""
                << ",\"endpoint\":\"start\"" << ",\"status\":\"optimized\""
                << ",\"from_x\":" << start.x() << ",\"from_y\":" << start.y()
                << ",\"to_x\":" << start_result.point.x() << ",\"to_y\":" << start_result.point.y()
                << ",\"clearance_before\":" << start_result.original_clearance
                << ",\"clearance_after\":" << start_result.optimized_clearance
                << ",\"travel\":" << start_result.travel_distance
                << ",\"expanded\":" << start_result.expanded_cells << ",\"ok\":1}";
            g_nav_logger.write("plan.jsonl", log.str());
        }
    }

    // 从优化后的起点搜索，代价为无穷大表示没有路径
    double jps_result = jps_search.planPath(start_result.point, goal, route);

    if (jps_result == INFINITY)
    {
        RCLCPP_WARN(node->get_logger(), "No Path Found !!!\n");
        return false;
    }
    // 起点被移动：用 {原起点, 逃逸栅格路径, JPS 路径} 拼接新路径，去掉相邻的重复点
    if (start_result.changed())
    {
        std::vector<Eigen::Vector2d> route_with_escape;
        route_with_escape.reserve(1U + start_result.escape_grid_path.size() + route.size());
        const auto append_unique = [&route_with_escape](const Eigen::Vector2d &point)
        {
            if (route_with_escape.empty() ||
                (route_with_escape.back() - point).squaredNorm() > 1e-12)
            {
                route_with_escape.push_back(point);
            }
        };
        append_unique(start);
        for (const Eigen::Vector2i &grid : start_result.escape_grid_path)
        {
            append_unique(sdfMap.getOrigin() + grid.cast<double>() * sdfMap.getScale());
        }
        for (const Eigen::Vector2d &point : route)
        {
            append_unique(point);
        }
        route.swap(route_with_escape);
    }

    return true;
}

// 把 JPS 路径 route 和起止状态交给 jps_search.getKinoNodes，按 Kino_JPS.* 参数生成带时间的
// 采样点 flat_traj_，作为后端优化的初值，route 同时被替换为采样点位置。
// start_state 与 goal_state 为 2x3 矩阵，三列依次是位置 m、速度 m/s、加速度 m/s^2。
void GlobalPlanner::JPS_KinoOptimize(JPS::JPS2DSearch &jps_search,
                                     std::vector<Eigen::Vector2d> &route, FlatTrajData &flat_traj_,
                                     const Eigen::Matrix<double, 2, 3> &start_state,
                                     const Eigen::Matrix<double, 2, 3> &goal_state)
{
    // 直接调用JPS搜索器接口，传递状态矩阵
    jps_search.getKinoNodes(start_state, goal_state, config.kino_jps_cut_traj_length,
                            config.kino_jps_sample_time, config.kino_jps_yaw_weight,
                            config.kino_jps_distance_weight, config.kino_jps_max_vel,
                            config.kino_jps_max_acc, route, flat_traj_);
}

// 检查轨迹的中间点是否有双线性插值 SDF 值小于 safeDis 的点，有则返回 true。
// 只检查中间点，不检查分段之间的曲线，safeDis 单位 m。
bool GlobalPlanner::CheckTrajCollision(MincoTraj_Params &trajParams, const double safeDis)
{
    for (size_t i = 0; i < trajParams.points.cols(); i++)
    {
        Eigen::Vector2d pos = trajParams.points.col(i);
        if (sdfMap.getDistWithGradBilinear(pos) < safeDis)
        {
            return true;
        }
    }
    return false;
}

// 标记每个中间点周围是否宽敞，结果写入 trajParams.is_point_spacious。
// 双线性插值 SDF 值不小于 safeDis 的点为宽敞，safeDis 单位 m。
void GlobalPlanner::CheckTrajSpacity(MincoTraj_Params &trajParams, const double safeDis)
{
    trajParams.is_point_spacious.resize(trajParams.points.cols());
    for (size_t i = 0; i < trajParams.points.cols(); i++)
    {
        Eigen::Vector2d pos = trajParams.points.col(i);
        if (sdfMap.getDistWithGradBilinear(pos) >= safeDis)
        {
            trajParams.is_point_spacious[i] = true;
        }
        else
        {
            trajParams.is_point_spacious[i] = false;
        }
    }
}

// 在当前轨迹 traj 上按 0.01 s 间隔采样，找到离 pos_input 最近的时刻 time_out，单位 s，
// 并把该时刻的位置、速度、加速度依次写入 state_out 的三列。用于 ONLY_OPTIMIZE，
// 只需要起点状态和起点时间。
void GlobalPlanner::GetTimeofClosestPointInTraj(const Eigen::Vector2d &pos_input,
                                                Eigen::Matrix<double, 2, 3> &state_out,
                                                double &time_out)
{
    double dt = 0.01; // Sampling interval
    double min_dist = DBL_MAX;
    double closest_time = 0.0;

    // Perform dense sampling over the trajectory
    for (double t = 0.0; t <= traj.getTotalDuration(); t += dt)
    {
        Eigen::Vector2d pos = traj.getPos(t);
        double dist = (pos - pos_input).norm();
        if (dist < min_dist)
        {
            min_dist = dist;
            closest_time = t;
        }
    }

    // Output the state at the closest time
    time_out = closest_time;
    state_out.col(0) = traj.getPos(time_out);
    state_out.col(1) = traj.getVel(time_out);
    state_out.col(2) = traj.getAcc(time_out);
}

// 在当前轨迹 traj 上按 0.02 s 间隔采样，找到离 pos_input 最近的时刻，
// 把该时刻的位置、速度、加速度依次写入 state_out 的三列，
// 并把轨迹起点到该时刻的位置序列写入 traj_points_out。用于 PARTIAL_REPLAN，
// 保留已经走过的轨迹部分作为新路径的前缀。
void GlobalPlanner::GetTimeofClosestPointInTraj(const Eigen::Vector2d &pos_input,
                                                Eigen::Matrix<double, 2, 3> &state_out,
                                                std::vector<Eigen::Vector2d> &traj_points_out)
{
    double dt = 0.02; // Sampling interval
    double min_dist = DBL_MAX;
    double closest_time = 0.0;

    // Perform dense sampling over the trajectory
    for (double t = 0.0; t <= traj.getTotalDuration(); t += dt)
    {
        Eigen::Vector2d pos = traj.getPos(t);
        double dist = (pos - pos_input).norm();
        if (dist < min_dist)
        {
            min_dist = dist;
            closest_time = t;
        }
    }

    // Output the state at the closest time
    state_out.col(0) = traj.getPos(closest_time);
    state_out.col(1) = traj.getVel(closest_time);
    state_out.col(2) = traj.getAcc(closest_time);

    // Generate trajectory points up to the closest point
    traj_points_out.clear();
    for (double t = 0.0; t <= closest_time; t += dt)
    {
        traj_points_out.push_back(traj.getPos(t));
    }
}

// 由规划坐标系下的 trajParams_output 和 trajParams_output_pre 生成发布与可视化使用的轨迹。
// 首末端位置和所有中间点的 x、y 都加 0.5 * voxelWidth（单位 m），速度和加速度不变，
// 再用 MINCO 重新生成 Trajectory，分别保存到 traj_real_world 和 traj_pre_real_world。
// JPS 的路径点取栅格左下角坐标，加半个栅格后落在栅格中心。
void GlobalPlanner::ConstructRealWorldTraj()
{
    // 将每个控制点的 x,y 添加0.5*voxel size的偏移
    trajParams_output_real_world = trajParams_output;
    trajParams_output_real_world.headPVA(0, 0) += 0.5 * config.voxelWidth;
    trajParams_output_real_world.headPVA(1, 0) += 0.5 * config.voxelWidth;
    for (size_t i = 0; i < trajParams_output_real_world.points.cols(); i++)
    {
        trajParams_output_real_world.points(0, i) += 0.5 * config.voxelWidth;
        trajParams_output_real_world.points(1, i) += 0.5 * config.voxelWidth;
    }
    trajParams_output_real_world.tailPVA(0, 0) += 0.5 * config.voxelWidth;
    trajParams_output_real_world.tailPVA(1, 0) += 0.5 * config.voxelWidth;

    minco::MINCO_S3NU minco;
    minco.setConditions(trajParams_output_real_world.headPVA, trajParams_output_real_world.tailPVA,
                        trajParams_output_real_world.pieceNum);
    minco.setParameters(trajParams_output_real_world.points, trajParams_output_real_world.times);
    minco.getTrajectory(traj_real_world);

    //  Pre
    trajParams_output_pre_real_world = trajParams_output_pre;
    trajParams_output_pre_real_world.headPVA(0, 0) += 0.5 * config.voxelWidth;
    trajParams_output_pre_real_world.headPVA(1, 0) += 0.5 * config.voxelWidth;
    for (size_t i = 0; i < trajParams_output_pre_real_world.points.cols(); i++)
    {
        trajParams_output_pre_real_world.points(0, i) += 0.5 * config.voxelWidth;
        trajParams_output_pre_real_world.points(1, i) += 0.5 * config.voxelWidth;
    }
    trajParams_output_pre_real_world.tailPVA(0, 0) += 0.5 * config.voxelWidth;
    trajParams_output_pre_real_world.tailPVA(1, 0) += 0.5 * config.voxelWidth;
    minco.setConditions(trajParams_output_pre_real_world.headPVA,
                        trajParams_output_pre_real_world.tailPVA,
                        trajParams_output_pre_real_world.pieceNum);
    minco.setParameters(trajParams_output_pre_real_world.points,
                        trajParams_output_pre_real_world.times);
    minco.getTrajectory(traj_pre_real_world);
}

// 执行一次规划，由 FSMCallBack_Timer 每 50 ms 在 have_plan 或 goal_changed 时调用。
// start 与 goal 位于 map 坐标系，单位 m。主要步骤：
// 1. 对 goal 做端点优化，目标所在栅格不安全时移到最近的安全栅格中心，失败则放弃本次规划。
// 2. 选择规划模式：
//    TOTAL_REPLAN: goal_changed 为真时，JPS 前端搜索整条路径，再用 getKinoNodes 生成初值。
//    PARTIAL_REPLAN: 没有新目标，且上一条轨迹的中间点离障碍小于 replan_wpt_safeDis、
//      目标被端点优化移动，或最近点速度从高于 replan_velocity_threshold 降到低于它时，
//      保留上一条轨迹中机器人已走过的部分，从当前最近点起重新搜索剩余路径。
//    ONLY_OPTIMIZE: 没有新目标也无需修补时，把上一条轨迹最近点之后的部分均分重采样，
//      不再搜索，直接作为优化初值。
// 3. 用 GCOPTER 优化初值：TOTAL_REPLAN 与 PARTIAL_REPLAN 先做前置优化再做后置优化，
//    ONLY_OPTIMIZE 只做后置优化。
// 4. 保存结果，标记中间点是否宽敞，换算为 real world 轨迹，计算穿洞区间，
//    发布 MincoTrajectory 并更新 RViz 可视化。
// 任一步骤失败都向 plan.jsonl 记录原因并直接返回，保留上一次的规划结果。
void GlobalPlanner::plan(Eigen::Vector2d start, Eigen::Vector2d goal)
{
    fusion_plan_succeeded_ = false;
    // std::cout << "[GLOBAL PLANNER DEBUG] plan函数开始执行" << std::endl;
    // std::cout << "[GLOBAL PLANNER DEBUG] 起点: (" << start.x() << ", " << start.y() << ")" << std::endl;
    // std::cout << "[GLOBAL PLANNER DEBUG] 终点: (" << goal.x() << ", " << goal.y() << ")" << std::endl;

    // 后端优化的初值：UnOccupied_traj_pts 为 [x, y, 第三分量, 时刻] 的采样点，
    // UnOccupied_times 为各分段时长，start_state 与 final_state 为首末端 2x3 位置、速度、加速度
    FlatTrajData flat_traj_;
    flat_traj_.UnOccupied_traj_pts.clear();
    flat_traj_.UnOccupied_times.resize(0);
    flat_traj_.start_state.setZero();
    flat_traj_.final_state.setZero();
    flat_traj_.if_cut = false;
    enum class PlanState
    {
        TOTAL_REPLAN,
        PARTIAL_REPLAN,
        ONLY_OPTIMIZE,
    };
    bool is_goal_optimized = false;
    std::string plan_mode = "TOTAL_REPLAN";
    size_t route_size = 0;
    std::vector<Eigen::Vector2d> candidate_route;
    double front_ms = 0.0;
    double backend_ms = 0.0;

    {
        std::ostringstream log;
        log << json_time_prefix(node->now()) << ",\"event\":\"plan_start\""
            << ",\"start_x\":" << start.x() << ",\"start_y\":" << start.y()
            << ",\"goal_x\":" << goal.x() << ",\"goal_y\":" << goal.y()
            << ",\"have_plan\":" << (have_plan ? 1 : 0)
            << ",\"goal_changed\":" << (goal_changed ? 1 : 0) << "}";
        g_nav_logger.write("plan.jsonl", log.str());
    }

    // Geometry shifts retain the world trajectory. Only the remaining curve is
    // relevant: a traversed prefix may already have left the rolling window.
    // Unknown coverage must not reach the 1e10 out-of-map SDF sentinel.
    auto retain_unverified = [&](const char *reason) {
        RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
            "Retaining previous trajectory; map coverage unverified: %s", reason);
        g_nav_logger.write("plan.jsonl", json_time_prefix(node->now()) +
            ",\"event\":\"plan_deferred\",\"reason\":\"" + reason +
            "\",\"map_coverage\":\"unverified\",\"retained_previous_trajectory\":" +
            (have_plan ? "true}" : "false}"));
    };
    const Eigen::Vector2d ego_position(odom.pose.pose.position.x, odom.pose.pose.position.y);
    bool next_velocity_above_threshold = prev_velocity_above_threshold;

    // 步骤 1：目标端点优化。候选成功后才写回活动目标和 RViz 标记。
    const gcopter::EndpointOptimizationLimits endpoint_limits{
        config.jps_safe_dis, config.endpoint_optimize_max_distance,
        config.endpoint_optimize_max_expanded_cells};
    const gcopter::EndpointOptimizationResult goal_result =
        gcopter::optimizeEndpoint(sdfMap, goal, endpoint_limits);
    if (!goal_result.success())
    {
        if (goal_result.status == gcopter::EndpointOptimizationStatus::OUT_OF_MAP)
            retain_unverified("goal_outside_map");
        RCLCPP_ERROR(node->get_logger(),
                     "Goal endpoint optimization failed: reason=%s, clearance=%.3f, expanded=%d",
                     gcopter::endpointOptimizationStatusName(goal_result.status),
                     goal_result.original_clearance, goal_result.expanded_cells);
        g_nav_logger.write(
            "plan.jsonl",
            json_time_prefix(node->now()) +
                ",\"event\":\"plan_failed\",\"reason\":\"goal_endpoint_optimization_failed\",\"detail\":\"" +
                gcopter::endpointOptimizationStatusName(goal_result.status) + "\"}");
        return;
    }
    if (goal_result.changed())
    {
        goal = goal_result.point;
        is_goal_optimized = true;
        RCLCPP_WARN(node->get_logger(),
                    "Goal endpoint optimized: clearance %.3f -> %.3f, travel=%.3f, expanded=%d",
                    goal_result.original_clearance, goal_result.optimized_clearance,
                    goal_result.travel_distance, goal_result.expanded_cells);
    }

    if (have_plan && !goal_changed)
    {
        if (!gcopter::validTrajectory(traj))
        {
            retain_unverified("invalid_previous_trajectory");
            return;
        }
        const double remaining_start = gcopter::closestTrajectoryTime(traj, ego_position);
        if (gcopter::remainingTrajectoryCoverage(traj, remaining_start, sdfMap,
                0.5 * config.voxelWidth) != gcopter::TrajectoryCoverage::COVERED)
        {
            retain_unverified("remaining_trajectory_outside_map");
            return;
        }
    }

    // 步骤 2：选择规划模式。有新目标走 TOTAL_REPLAN，否则要求已有轨迹，
    // 再按碰撞和速度状态选择 PARTIAL_REPLAN 或 ONLY_OPTIMIZE
    PlanState FSM_Replan = PlanState::TOTAL_REPLAN;
    if (goal_changed)
    {
        FSM_Replan = PlanState::TOTAL_REPLAN;
        plan_mode = "TOTAL_REPLAN";
        std::cout << "[GLOBAL PLANNER DEBUG] 目标改变，使用TOTAL_REPLAN" << std::endl;
    }
    else
    {
        if (!have_plan)
        {
            g_nav_logger.write("plan.jsonl",
                               json_time_prefix(node->now()) +
                                   ",\"event\":\"plan_skip\",\"reason\":\"no_existing_plan\"}");
            return;
        }
        if (CheckTrajCollision(trajParams_output, config.replan_wpt_safeDis) || is_goal_optimized)
        {
            FSM_Replan = PlanState::PARTIAL_REPLAN;
            plan_mode = "PARTIAL_REPLAN";
            std::cout << "[GLOBAL PLANNER DEBUG] 轨迹碰撞，使用PARTIAL_REPLAN" << std::endl;
        }
        else
        {
            // 检测速度是否从高于阈值变为低于阈值。投影点取上一条轨迹上离里程计位置最近的点，
            // prev_velocity_above_threshold 记录上一个周期的结果，初值为 true
            Eigen::Matrix<double, 2, 3> state_closest;
            double time_closest;
            Eigen::Vector2d ego_pose_check =
                Eigen::Vector2d(odom.pose.pose.position.x, odom.pose.pose.position.y);
            GetTimeofClosestPointInTraj(ego_pose_check, state_closest, time_closest);
            double current_velocity = state_closest.col(1).norm(); // 投影点速度大小
            bool current_above_threshold = (current_velocity >= config.replan_velocity_threshold);

            // 检测高→低转换
            if (prev_velocity_above_threshold && !current_above_threshold)
            {
                // 速度从高变低，触发一次局部重规划
                FSM_Replan = PlanState::PARTIAL_REPLAN;
                plan_mode = "PARTIAL_REPLAN";
                std::cout << "[GLOBAL PLANNER DEBUG] 速度从高(" << current_velocity
                          << ")变低于阈值(" << config.replan_velocity_threshold
                          << ")，触发PARTIAL_REPLAN" << std::endl;
            }
            else
            {
                FSM_Replan = PlanState::ONLY_OPTIMIZE;
                plan_mode = "ONLY_OPTIMIZE";
                std::cout << "[GLOBAL PLANNER DEBUG] 轨迹安全，使用ONLY_OPTIMIZE (vel="
                          << current_velocity << ")" << std::endl;
            }

            // 更新速度状态
            next_velocity_above_threshold = current_above_threshold;
        }
    }
    // 地图、里程计与规划处于同一默认互斥回调组，规划期间不会并发改写 sdfMap。
    // 规划前只建立一份不可变快照，JPS 和 GCOPTER 共享它，避免每次规划
    // 为前端和后端分别复制一份整张地图数组（默认 200 m 窗口为 4000000 格）。
    const auto planning_map = std::make_shared<sdf_map::SDFMap>(sdfMap);

    // 前端计时开始，随后按模式生成优化初值 flat_traj_
    std::chrono::steady_clock::time_point t_start_front = std::chrono::steady_clock::now();
    if (FSM_Replan == PlanState::TOTAL_REPLAN)
    {
        std::cout << "Total Replan" << std::endl;
        std::vector<Eigen::Vector2d> route;
        JPS::JPS2DSearch jps_search(planning_map, config.jps_safe_dis);
        jps_search.setOmniMode(config.is_omni);
        jps_search.setDirectionalAccessMap(&directionalAccessMap);
        if (!JPS_FrontSearch(jps_search, start, goal, route))
        {
            g_nav_logger.write(
                "plan.jsonl",
                json_time_prefix(node->now()) +
                    ",\"event\":\"plan_failed\",\"mode\":\"TOTAL_REPLAN\",\"reason\":\"jps_front_search_failed\"}");
            return;
        }
        route_size = route.size();
        candidate_route = route;

        // 起始状态 start_state 的位置、速度、加速度三列，来源按优先级为：
        // 1. replan_use_prev_traj 为真且有上一条轨迹：速度和加速度取上一条轨迹上离
        //    search_start 最近点的值，位置仍为 start。
        // 2. 否则有里程计：位置取里程计位置，速度取里程计 twist 线速度，加速度为 0。
        // 3. 否则速度和加速度为 0。
        Eigen::Matrix<double, 2, 3> start_state = Eigen::Matrix<double, 2, 3>::Zero();
        Eigen::Matrix<double, 2, 3> goal_state = Eigen::Matrix<double, 2, 3>::Zero();

        // 设置起始位置
        start_state.col(0) = start;

        // 如果有odom和上一次轨迹，则获取最近点的速度加速度
        if (config.replan_use_prev_traj && odomInitialized && have_plan && traj.getPieceNum() > 0)
        {
            Eigen::Matrix<double, 2, 3> state_from_traj;
            double time;
            Eigen::Vector2d search_start = start;
            if (config.is_plan_from_ego_pose)
            {
                search_start =
                    Eigen::Vector2d(odom.pose.pose.position.x, odom.pose.pose.position.y);
            }
            GetTimeofClosestPointInTraj(search_start, state_from_traj, time);
            start_state.col(1) = state_from_traj.col(1); // 速度
            start_state.col(2) = state_from_traj.col(2); // 加速度

            RCLCPP_INFO(
                node->get_logger(),
                "TOTAL_REPLAN: using initial velocity from prev traj (%.2f, %.2f), acceleration (%.2f, %.2f)",
                start_state(0, 1), start_state(1, 1), start_state(0, 2), start_state(1, 2));
        }
        else if (odomInitialized)
        {
            // Odometry.twist 在 child frame 中表达，G1 参考可倾斜或躺卧，使用完整姿态投影到 map。
            start_state.col(0) =
                Eigen::Vector2d(odom.pose.pose.position.x, odom.pose.pose.position.y);
            const auto &orientation = odom.pose.pose.orientation;
            const Eigen::Quaterniond reference_to_map(orientation.w, orientation.x, orientation.y, orientation.z);
            const Eigen::Vector3d velocity_map = reference_to_map.normalized() *
                Eigen::Vector3d(odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z);
            start_state.col(1) = velocity_map.head<2>();
            start_state.col(2).setZero();

            RCLCPP_INFO(node->get_logger(), "TOTAL_REPLAN: using odom velocity (%.2f, %.2f)",
                        start_state(0, 1), start_state(1, 1));
        }
        else
        {
            start_state.col(1) = Eigen::Vector2d(0.0, 0.0);
            start_state.col(2).setZero();
            RCLCPP_INFO(node->get_logger(), "TOTAL_REPLAN: using zero initial velocity");
        }

        // 目标状态：位置为 goal，速度和加速度为 0
        goal_state.col(0) = goal;
        goal_state.col(1).setZero();
        goal_state.col(2).setZero();

        // 调用新的JPS_KinoOptimize
        JPS_KinoOptimize(jps_search, route, flat_traj_, start_state, goal_state);

        RCLCPP_INFO(node->get_logger(), "Path Found, Size = %ld\n", route.size());
    }
    // ONLY_OPTIMIZE：不搜索，把上一条轨迹最近点之后的部分重采样为初值
    else if (FSM_Replan == PlanState::ONLY_OPTIMIZE)
    {
        std::cout << "Only Optimize" << std::endl;
        Eigen::Matrix<double, 2, 3> state_closest;
        double time_closest;
        Eigen::Vector2d ego_pose =
            Eigen::Vector2d(odom.pose.pose.position.x, odom.pose.pose.position.y);
        GetTimeofClosestPointInTraj(ego_pose, state_closest, time_closest);

        // 手动初始化flat_traj_
        flat_traj_.UnOccupied_traj_pts.clear();
        flat_traj_.UnOccupied_times.resize(0);
        flat_traj_.start_state = state_closest;
        flat_traj_.final_state.setZero();
        flat_traj_.if_cut = false;

        // Redistribute time for the rest of the trajectory(Resample)
        double prior_traj_time = traj.getTotalDuration();
        double new_sampletime =
            (prior_traj_time - time_closest) /
            std::max(int((prior_traj_time - time_closest) / config.kino_jps_sample_time + 0.5), 3);

        // 添加中间采样点
        double samplet = 0.0;
        for (samplet = new_sampletime; samplet < prior_traj_time - time_closest - 1e-3;
             samplet += new_sampletime)
        {
            Eigen::Vector2d pos;
            pos = traj.getPos(time_closest + samplet);
            flat_traj_.UnOccupied_traj_pts.emplace_back(
                Eigen::Vector4d(pos.x(), pos.y(), 0.3, samplet));
        }

        // 设置最终状态
        flat_traj_.final_state.col(0) = traj.getPos(prior_traj_time);

        // 时间向量大小 = 轨迹点数 + 1
        flat_traj_.UnOccupied_times.resize(flat_traj_.UnOccupied_traj_pts.size() + 1);
        flat_traj_.UnOccupied_times.setOnes();
        flat_traj_.UnOccupied_times *= new_sampletime;
        flat_traj_.UnOccupied_times(flat_traj_.UnOccupied_times.size() - 1) =
            prior_traj_time - time_closest - samplet + new_sampletime;

        // 设置轨迹点高度
        for (size_t i = 0; i < flat_traj_.UnOccupied_traj_pts.size(); i++)
        {
            flat_traj_.UnOccupied_traj_pts[i].z() = 0.3;
        }
    }

    else if (FSM_Replan == PlanState::PARTIAL_REPLAN)
    {
        std::cout << "Partial Replan" << std::endl;
        bool is_jps_failed = false;
        Eigen::Matrix<double, 2, 3> state_start;
        std::vector<Eigen::Vector2d> start_to_now_pts;
        Eigen::Vector2d ego_pose =
            Eigen::Vector2d(odom.pose.pose.position.x, odom.pose.pose.position.y);
        GetTimeofClosestPointInTraj(ego_pose, state_start, start_to_now_pts);
        std::vector<Eigen::Vector2d> route;
        JPS::JPS2DSearch jps_search(planning_map, config.jps_safe_dis);
        jps_search.setOmniMode(config.is_omni);
        jps_search.setDirectionalAccessMap(&directionalAccessMap);

        if (!JPS_FrontSearch(jps_search, start_to_now_pts.back(), goal, route))
        {
            is_jps_failed = true;
            route = start_to_now_pts;
            while (!route.empty() && route.size() < 5)
            {
                route.push_back(route.back());
            }
            std::cout << "route size: " << route.size() << std::endl;
        }
        if (!is_jps_failed)
        {
            route.insert(route.begin(), start_to_now_pts.begin(), start_to_now_pts.end() - 1);
        }
        route_size = route.size();
        candidate_route = route;

        // 构建目标状态
        Eigen::Matrix<double, 2, 3> goal_state = Eigen::Matrix<double, 2, 3>::Zero();
        goal_state.col(0) = goal;
        goal_state.col(1).setZero();
        goal_state.col(2).setZero();

        // 调用新的JPS_KinoOptimize
        JPS_KinoOptimize(jps_search, route, flat_traj_, state_start, goal_state);

        // 设置起始状态（保持与之前一致）
        flat_traj_.start_state = state_start;

        std::cout << "KinoOptimize Done" << std::endl;

        RCLCPP_INFO(node->get_logger(), "Path Found, Size = %ld\n", route.size());
    }
    else
    {
        RCLCPP_ERROR(node->get_logger(), "FSM_Replan Error !!!\n");
        g_nav_logger.write("plan.jsonl",
                           json_time_prefix(node->now()) +
                               ",\"event\":\"plan_failed\",\"reason\":\"fsm_replan_error\"}");
        return;
    }

    std::chrono::steady_clock::time_point t_start_backend = std::chrono::steady_clock::now();
    front_ms = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
                   t_start_backend - t_start_front)
                   .count();
    std::cout << "Time cost front search: "
              << std::chrono::duration_cast<std::chrono::duration<double>>(t_start_backend -
                                                                           t_start_front)
                     .count()
              << " seconds." << std::endl;
    // 数据验证
    std::cout << "[GLOBAL PLANNER DEBUG] 数据验证:" << std::endl;
    std::cout << "[GLOBAL PLANNER DEBUG] 轨迹点数: " << flat_traj_.UnOccupied_traj_pts.size()
              << std::endl;
    std::cout << "[GLOBAL PLANNER DEBUG] 时间向量大小: " << flat_traj_.UnOccupied_times.size()
              << std::endl;

    // 验证数据结构
    if (flat_traj_.UnOccupied_traj_pts.size() == 0)
    {
        RCLCPP_ERROR(node->get_logger(), "轨迹点为空，无法进行优化");
        g_nav_logger.write("plan.jsonl", json_time_prefix(node->now()) +
                                             ",\"event\":\"plan_failed\",\"mode\":\"" + plan_mode +
                                             "\",\"reason\":\"empty_flat_traj\"}");
        return;
    }

    // 基本验证：时间向量不应为空
    if (flat_traj_.UnOccupied_times.size() == 0)
    {
        RCLCPP_WARN(node->get_logger(), "时间向量为空，使用默认采样时间");
        // 设置默认时间向量
        int time_size = flat_traj_.UnOccupied_traj_pts.size() + 1;
        flat_traj_.UnOccupied_times.resize(time_size);
        flat_traj_.UnOccupied_times.setConstant(config.kino_jps_sample_time);
        flat_traj_.UnOccupied_times(0) = 0.0;
    }

    // 打印调试信息
    // if (flat_traj_.UnOccupied_traj_pts.size() > 0) {
    //     std::cout << "[GLOBAL PLANNER DEBUG] 第一个轨迹点: "
    //             << flat_traj_.UnOccupied_traj_pts[0].transpose() << std::endl;
    //     if (flat_traj_.UnOccupied_times.size() > 0) {
    //         std::cout << "[GLOBAL PLANNER DEBUG] 时间向量第一个元素: "
    //                 << flat_traj_.UnOccupied_times[0] << std::endl;
    //     }
    // }

    gcopter::GCOPTER_PolytopeSFC gcopter;

    // magnitudeBounds = [v_max, acc_max, sdf_safe_dis]^T
    // penaltyWeights = [pos_weight, vel_weight, acc_weight, time_weight, path_weight]^T
    // initialize some constraint parameters
    Eigen::VectorXd magnitudeBounds(3);
    Eigen::VectorXd penaltyWeights(5);
    magnitudeBounds(0) = config.maxVelMag;
    magnitudeBounds(1) = config.maxAccMag;
    magnitudeBounds(2) = config.safeDisMag;
    penaltyWeights(0) = (config.chiVec)[0];
    penaltyWeights(1) = (config.chiVec)[1];
    penaltyWeights(2) = (config.chiVec)[2];
    penaltyWeights(3) = (config.chiVec)[3];
    penaltyWeights(4) = (config.chiVec)[4];
    const int quadratureRes = config.integralIntervs;

    Trajectory<5, 2> candidate_pre, candidate;

    if (!gcopter.setup(config.weightT, flat_traj_, planning_map,
                       config.smoothingEps, quadratureRes, magnitudeBounds, penaltyWeights))
    {
        g_nav_logger.write("plan.jsonl", json_time_prefix(node->now()) +
                                             ",\"event\":\"plan_failed\",\"mode\":\"" + plan_mode +
                                             "\",\"reason\":\"gcopter_setup_failed\"}");
        return;
    }

    lbfgs::lbfgs_parameter_t lbfgs_params;
    lbfgs_params.mem_size = config.lbfgs_mem_size;
    lbfgs_params.past = config.lbfgs_past;
    lbfgs_params.min_step = config.lbfgs_min_step;
    lbfgs_params.g_epsilon = config.lbfgs_g_epsilon;
    lbfgs_params.delta = config.lbfgs_delta;
    lbfgs_params.max_linesearch = config.lbfgs_max_linesearch;
    lbfgs_params.max_iterations = config.lbfgs_max_iterations;

    bool optimization_succeeded = false;
    gcopter.optimize(candidate_pre, candidate, lbfgs_params,
                     FSM_Replan != PlanState::ONLY_OPTIMIZE, &optimization_succeeded);
    const auto &candidate_params = gcopter.trajParams_output;
    if (!optimization_succeeded || !gcopter::validTrajectory(candidate) ||
        (FSM_Replan != PlanState::ONLY_OPTIMIZE && !gcopter::validTrajectory(candidate_pre)) ||
        !candidate_params.headPVA.allFinite() || !candidate_params.tailPVA.allFinite() ||
        !candidate_params.points.allFinite() || !candidate_params.times.allFinite() ||
        (candidate_params.times.array() <= 0.0).any())
    {
        g_nav_logger.write("plan.jsonl", json_time_prefix(node->now()) +
            ",\"event\":\"plan_failed\",\"reason\":\"gcopter_optimization_failed\","
            "\"retained_previous_trajectory\":" + (have_plan ? "true}" : "false}"));
        return;
    }
    const double candidate_start = config.is_plan_from_ego_pose && odomInitialized ?
        gcopter::closestTrajectoryTime(candidate, ego_position) : 0.0;
    if (gcopter::remainingTrajectoryCoverage(candidate, candidate_start, sdfMap,
            0.5 * config.voxelWidth) != gcopter::TrajectoryCoverage::COVERED)
    {
        retain_unverified("candidate_trajectory_outside_map");
        return;
    }
    backend_ms = std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
                     std::chrono::steady_clock::now() - t_start_backend)
                     .count();

    // All fallible candidate checks precede the commit. Failure retains the
    // accepted trajectory, its goal, FSM state and published world geometry.
    if (FSM_Replan != PlanState::ONLY_OPTIMIZE)
    {
        traj_pre = std::move(candidate_pre);
        trajParams_output_pre = gcopter.trajParams_output_pre;
    }
    traj = std::move(candidate);
    trajParams_output = candidate_params;
    goal_changed = false;
    prev_velocity_above_threshold = next_velocity_above_threshold;
    if (is_goal_optimized)
    {
        startGoal[1] = goal;
        visualizer.visualizeStartGoal(goal, 0.25, startGoal.size());
    }
    have_plan = true;
    if (!candidate_route.empty()) visualizer.visualizeRoute(candidate_route);

    CheckTrajSpacity(trajParams_output, config.spaciousSafeDis);
    ConstructRealWorldTraj();
    trajParams_output_real_world.cross_hole_intervals.clear();
    if (crossHoleChecker.ready())
    {
        trajParams_output_real_world.cross_hole_intervals =
            crossHoleChecker.computeIntervals(traj_real_world);
        if (!trajParams_output_real_world.cross_hole_intervals.empty())
        {
            for (const auto &interval : trajParams_output_real_world.cross_hole_intervals)
            {
                RCLCPP_INFO(node->get_logger(),
                            "[cross_hole] raw=[%.3f, %.3f] active=[%.3f, %.3f] black_px=%d",
                            interval.enter_time, interval.exit_time, interval.active_start_time,
                            interval.active_end_time, interval.black_pixel_count);
            }
        }
    }
    publishMincoTrajectory(trajParams_output_real_world);
    if (fusion_mode_ && !fusion_plan_succeeded_) return;
    if (fusion_mode_) {
        navigationEvent("planned", "trajectory_validated", true);
    }
    {
        std::ostringstream log;
        log << json_time_prefix(node->now()) << ",\"event\":\"plan_result\"" << ",\"mode\":\""
            << plan_mode << "\"" << ",\"route_size\":" << route_size << ",\"front_ms\":" << front_ms
            << ",\"backend_ms\":" << backend_ms
            << ",\"piece_n\":" << trajParams_output_real_world.pieceNum
            << ",\"total_time\":" << traj_real_world.getTotalDuration()
            << ",\"goal_optimized\":" << (is_goal_optimized ? 1 : 0) << ",\"ok\":1" << "}";
        g_nav_logger.write("plan.jsonl", log.str());
    }

    if (traj_pre.getPieceNum() > 0)
    {
        trajStamp = node->now().seconds();
        visualizer.visualizeTrajectory_Pre(traj_pre_real_world);
    }

    if (traj.getPieceNum() > 0)
    {
        trajStamp = node->now().seconds();
        visualizer.visualizeTrajectory(traj_real_world, trajParams_output_real_world);
        visualizer.visualizeCrossHoleTrajectory(traj_real_world,
                                                trajParams_output_real_world.cross_hole_intervals);
    }
}


void GlobalPlanner::navigationGoal(const plan_interfaces::msg::NavigationGoal &msg)
{
    if (msg.header.frame_id != "map" || !std::isfinite(msg.x) || !std::isfinite(msg.y) ||
        (msg.has_yaw && !std::isfinite(msg.yaw))) return;
    std::lock_guard<std::mutex> lock(fusion_mutex_);
    if (!fusion_control_enabled_) {
        fusion_paused_goal_ = msg;
        fusion_paused_goal_pending_ = true;
        return;
    }
    fusion_paused_goal_pending_ = false;
    fusion_inbox_ = msg;
    fusion_pending_ = true; fusion_completed_ = false;
}

void GlobalPlanner::navigationControl(const plan_interfaces::msg::NavigationControl &msg)
{
    std::lock_guard<std::mutex> lock(fusion_mutex_);
    if (!msg.enabled || !msg.discard_previous_path) fusion_discard_seen_ = false;
    if (msg.enabled && msg.discard_previous_path &&
        (!fusion_discard_seen_ || msg.replacement_goal_id != fusion_discard_goal_id_)) {
        // This is an explicit route-edit command, applied once. Trajectory
        // storage is reset only by its owning default callback group.
        fusion_discard_seen_ = true;
        fusion_discard_goal_id_ = msg.replacement_goal_id;
        fusion_discard_pending_ = true;
    }
    fusion_control_enabled_ = msg.enabled;
    if (!msg.enabled) {
        fusion_pending_ = fusion_paused_goal_pending_ = false;
    } else if (fusion_paused_goal_pending_ && !msg.replacement_goal_id.empty() &&
               fusion_paused_goal_.goal_id == msg.replacement_goal_id) {
        // This names an explicit enable command, not a target identity permit.
        // Active goals otherwise need no binding to any control metadata.
        fusion_inbox_ = fusion_paused_goal_;
        fusion_pending_ = true;
        fusion_completed_ = false;
        fusion_paused_goal_pending_ = false;
    }
}

void GlobalPlanner::navigationEvent(const std::string &state, const std::string &reason, bool endpoint)
{
    if (!fusion_event_pub_ || fusion_goal_.goal_id.empty()) return;
    plan_interfaces::msg::NavigationEvent event;
    event.header.stamp = node->now(); event.header.frame_id = "map";
    event.map_session_id = fusion_goal_.map_session_id; event.goal_id = fusion_goal_.goal_id;
    event.generation = fusion_goal_.generation; event.control_epoch = fusion_goal_.control_epoch;
    event.state = state; event.reason = reason; event.has_endpoint = endpoint;
    if (endpoint) { event.endpoint_x = trajParams_output_real_world.tailPVA(0, 0);
                    event.endpoint_y = trajParams_output_real_world.tailPVA(1, 0); }
    fusion_event_pub_->publish(event);
}

void GlobalPlanner::FSMCallBack_Timer()
{
    if (fusion_mode_) {
        {
            std::lock_guard<std::mutex> lock(fusion_mutex_);
            if (fusion_discard_pending_) {
                const auto matches = [this](const std::string &goal_id) {
                    return !fusion_discard_goal_id_.empty() && goal_id == fusion_discard_goal_id_;
                };
                // A goal and its control heartbeat use separate ROS topics.
                // If the new goal already planned before this heartbeat, keep
                // that target's new trajectory; discard the replaced route.
                if (!matches(fusion_path_goal_id_)) {
                    have_plan = false;
                    traj.clear(); traj_pre.clear();
                }
                if (!matches(fusion_goal_.goal_id)) {
                    goalInitialized = goal_changed = false;
                    startGoal.clear();
                } else if (!have_plan) {
                    goal_changed = goalInitialized;
                }
                fusion_discard_pending_ = false;
            }
            if (fusion_completed_ || !fusion_control_enabled_) {
                have_plan = goal_changed = goalInitialized = false;
                startGoal.clear();
                return;
            }
            if (fusion_pending_) {
                fusion_goal_ = fusion_inbox_;
                fusion_pending_ = false;
                const Eigen::Vector2d start(odom.pose.pose.position.x, odom.pose.pose.position.y);
                startGoal = {start, Eigen::Vector2d(fusion_goal_.x, fusion_goal_.y)};
                goal_yaw = fusion_goal_.has_yaw ? fusion_goal_.yaw : 0.0;
                goal_changed = goalInitialized = true;
            }
        }
        if (!goalInitialized) return;
        if (!mapInitialized || !odomInitialized) return;
        // Start every replacement at the actual current pose, not a previous plan origin.
        if (startGoal.size() == 2) startGoal[0] = Eigen::Vector2d(odom.pose.pose.position.x, odom.pose.pose.position.y);
    }
    // A queue goal received before the first map/odom stays pending instead of
    // being silently lost. Cancellation clears this latch in the same executor.
    if (pending_queue_goal_ && mapInitialized && odomInitialized) {
        pending_queue_goal_ = false;
        targetCallBack(std::make_shared<geometry_msgs::msg::PoseStamped>(queued_pose_));
    }
    if (!fusion_mode_ && !config.is_plan_from_ego_pose && have_plan)
    {
        const double elapsed_time = node->now().seconds() - trajStamp;
        Eigen::Vector2d ego_pose = traj.getPos(elapsed_time).head(2);
        odom.pose.pose.position.x = ego_pose.x();
        odom.pose.pose.position.y = ego_pose.y();
        odom.pose.pose.position.z = 0.0;
        publishTrajectoryOdom(elapsed_time);
    }

    if ((have_plan || goal_changed) && startGoal.size() == 2)
    {
        const bool requested_new_plan = goal_changed;
        if (fusion_mode_ && requested_new_plan) {
            navigationEvent("planning", "new_target");
            have_plan = false;
        }
        std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        try { plan(startGoal[0], startGoal[1]); }
        catch (const std::exception &error) {
            if (!fusion_mode_) throw;
            fusion_plan_succeeded_ = false;
            RCLCPP_WARN(node->get_logger(), "Planning attempt failed: %s", error.what());
        }
        if (fusion_mode_ && !fusion_plan_succeeded_) {
            // Follow the classic planner's retry behavior; a failed replacement
            // does not terminate an accepted target or its available path.
            have_plan = false;
            goal_changed = true;
            navigationEvent("planning", "planning_retry");
        }
        std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
        std::chrono::duration<double> time_span =
            std::chrono::duration_cast<std::chrono::duration<double>>(end - start);
    }
    return;
}

// 初始化节点及规划状态机，通过 ROS executor 处理地图、目标、里程计与规划定时器。
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    // Create a shared node; parameters should be loaded via the node interface.
    auto node = rclcpp::Node::make_shared("global_planning_node");

    std::cout << "Global Planning Node Started !!!\n";
    GlobalPlanner global_planner(Config(node), node);
    std::cout << "Global Planner Initialized !!!\n";

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
