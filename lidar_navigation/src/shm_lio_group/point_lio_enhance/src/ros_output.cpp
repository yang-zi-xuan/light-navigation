#include "point_lio_enhance/ros_output.h"
#include "point_lio_enhance/parameters.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace
{

// 默认值来自 BPX reset_cov_output 中 pos 和 vel 的初始 P 对角项。
// 这些参数在启动时生效，明确标为只读，避免参数服务修改后输出仍使用旧值。
V3D readWorldVariancePrior(rclcpp::Node &node, const std::string &name,
                           const std::string &unit)
{
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = "Fixed positive variance prior in world XYZ, unit " + unit;
    descriptor.read_only = true;
    const auto values = node.declare_parameter<std::vector<double>>(
        name, {0.0001, 0.0001, 0.0001}, descriptor);
    if (values.size() != 3 ||
        !std::all_of(values.begin(), values.end(),
                     [](double value) { return std::isfinite(value) && value > 0.0; }))
    {
        throw std::invalid_argument(name + " must contain exactly 3 finite positive variances");
    }
    return V3D(values[0], values[1], values[2]);
}


constexpr double kMinLogFreeSpaceRatio = 0.10;

double readCsvLimitBytes(rclcpp::Node &node, const std::string &name, double default_mb)
{
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = "Positive CSV storage limit in MiB; read at startup, existing files are retained";
    descriptor.read_only = true;
    const double mb = node.declare_parameter<double>(name, default_mb, descriptor);
    const double bytes = mb * 1024.0 * 1024.0;
    if (!std::isfinite(bytes) || bytes <= 0.0)
        throw std::invalid_argument(name + " must be finite and positive");
    return bytes;
}

std::string makeCurrentTimeString()
{
    const auto now = std::chrono::system_clock::now();
    const auto now_time = std::chrono::system_clock::to_time_t(now);

    std::tm local_time{};
    localtime_r(&now_time, &local_time);

    std::ostringstream oss;
    oss << std::put_time(&local_time, "%Y%m%d_%H%M%S");
    return oss.str();
}

bool ensureParentDirectory(const std::string &file_path)
{
    const auto parent_path = std::filesystem::path(file_path).parent_path();
    if (parent_path.empty())
    {
        return true;
    }

    std::error_code ec;
    std::filesystem::create_directories(parent_path, ec);
    if (ec)
    {
        std::cerr << "[RosOutput] Failed to create PCD directory " << parent_path.string() << ": "
                  << ec.message() << std::endl;
        return false;
    }
    return true;
}

// 打开单个 CSV 并保留系统错误原因，避免启用日志后无文件且无提示。
bool openCsvLogFile(std::ofstream &stream, const std::filesystem::path &path)
{
    errno = 0;
    stream.open(path.string(), std::ios::out | std::ios::trunc);
    if (!stream.is_open())
    {
        const int error = errno;
        RCLCPP_ERROR(rclcpp::get_logger("RosOutput"), "Failed to open LIO CSV %s: %s",
                     path.string().c_str(), error == 0 ? "stream open failed" : std::strerror(error));
        return false;
    }
    return true;
}

void writeOdometryToStream(std::ofstream &log_file, const nav_msgs::msg::Odometry &odom)
{
    if (!log_file.is_open())
    {
        return;
    }

    const auto system_now = std::chrono::system_clock::now().time_since_epoch();
    const auto system_sec = std::chrono::duration_cast<std::chrono::seconds>(system_now);
    const auto system_nsec =
        std::chrono::duration_cast<std::chrono::nanoseconds>(system_now - system_sec);

    log_file << odom.header.stamp.sec << "," << odom.header.stamp.nanosec << ","
             << system_sec.count() << "," << system_nsec.count() << "," << odom.pose.pose.position.x
             << "," << odom.pose.pose.position.y << "," << odom.pose.pose.position.z << ","
             << odom.pose.pose.orientation.x << "," << odom.pose.pose.orientation.y << ","
             << odom.pose.pose.orientation.z << "," << odom.pose.pose.orientation.w << ","
             << odom.twist.twist.linear.x << "," << odom.twist.twist.linear.y << ","
             << odom.twist.twist.linear.z << "," << odom.twist.twist.angular.x << ","
             << odom.twist.twist.angular.y << "," << odom.twist.twist.angular.z << std::endl;
}
} // namespace

void RosOutput::init(std::shared_ptr<rclcpp::Node> &node,
                     std::unique_ptr<tf2_ros::TransformBroadcaster> *tf_br)
{
    rcl_interfaces::msg::ParameterDescriptor log_rate_descriptor;
    log_rate_descriptor.description = "CSV sampling rate in Hz; positive and at most 1e9, read at startup";
    log_rate_descriptor.read_only = true;
    const double log_rate_hz = node->declare_parameter<double>(
        "ros_output.log_rate_hz", 5.0, log_rate_descriptor);
    if (!std::isfinite(log_rate_hz) || log_rate_hz <= 0.0 || log_rate_hz > 1e9)
        throw std::invalid_argument("ros_output.log_rate_hz must be finite and in (0, 1e9]");
    log_period_ns_ = std::ceil(1e9L / log_rate_hz);
    log_max_session_bytes_ = readCsvLimitBytes(*node, "ros_output.log_max_session_mb", 64.0);
    log_max_total_bytes_ = readCsvLimitBytes(*node, "ros_output.log_max_total_mb", 512.0);

    gravity_aligned_position_variance_ = readWorldVariancePrior(
        *node, "ros_output.gravity_aligned_position_variance", "m^2");
    gravity_aligned_linear_velocity_variance_ = readWorldVariancePrior(
        *node, "ros_output.gravity_aligned_linear_velocity_variance", "m^2/s^2");

    // 点云 Publishers
    pub_primary_pointcloud_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(
        primary_pcl_topic, rclcpp::SensorDataQoS());
    pub_accumulated_pointcloud_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/cloud_accumulated", rclcpp::SensorDataQoS());

    // 里程计 Publishers
    pub_vehicle_odom_ =
        node->create_publisher<nav_msgs::msg::Odometry>(odom_topic, rclcpp::SensorDataQoS());
    pub_gravity_aligned_odom_ = node->create_publisher<nav_msgs::msg::Odometry>(
        odom_gravity_aligned_topic, rclcpp::SensorDataQoS());
    pub_imu_odom_ =
        node->create_publisher<nav_msgs::msg::Odometry>(odom_imu_topic, rclcpp::SensorDataQoS());
    pub_primary_lidar_odom_ =
        node->create_publisher<nav_msgs::msg::Odometry>(odom_lidar_topic, rclcpp::SensorDataQoS());

    // 轨迹 Publisher
    rcl_interfaces::msg::ParameterDescriptor path_limit;
    path_limit.description = "Maximum number of recent poses in /path, read at startup";
    path_limit.read_only = true;
    const auto max_poses = node->declare_parameter<int>("publish.path_max_poses", 600, path_limit);
    if (max_poses <= 0)
        throw std::invalid_argument("publish.path_max_poses must be positive");
    path_max_poses_ = static_cast<std::size_t>(max_poses);
    pub_path_ = node->create_publisher<nav_msgs::msg::Path>("/path", rclcpp::SensorDataQoS());

    // LIO 信息 Publishers
    pub_lio_info_ = node->create_publisher<point_lio_enhance::msg::LioInfo>("/point_lio_enhance/lio_info",
                                                                    rclcpp::SensorDataQoS());
    pub_lio_state_ = node->create_publisher<point_lio_enhance::msg::LioState>("/point_lio_enhance/lio_state",
                                                                      rclcpp::SensorDataQoS());

    // Map Save Service
    map_save_srv_ = node->create_service<std_srvs::srv::Trigger>(
        "map_save",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr req,
               std_srvs::srv::Trigger::Response::SharedPtr res)
        {
            this->mapSaveCallback(req, res);
        });

    // 保存 TF broadcaster 指针
    if (tf_br != nullptr)
    {
        tf_broadcaster_ = tf_br;
    }

    // 初始化静态 TF broadcaster
    static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node);

    // 静态 TF 均由外参参数生成：
    //   livox_frame(IMU) -> lidar_frame  : mapping.extrinsic_*_pl_wrt_imu
    //   base_link -> livox_frame(IMU)    : mapping.extrinsic_*_pl_wrt_base_link 与上一项组合
    // base_link 由 publishVehicleOdom 以动态 TF 挂在 world_frame 下。
    publishStaticTF(Lidar_R_wrt_IMU, Lidar_T_wrt_IMU, imu_frame, lidar_frame);
    publishStaticTF(IMU_R_wrt_Vehicle, IMU_T_wrt_Vehicle, reference_frame, imu_frame);

    // 初始化内部状态
    cloud_world_accumulated_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
    pcl_wait_save_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
    path_samples_.clear();
    scan_wait_num_ = 0;
    pcd_index_ = 0;

    if (!ros_output_log_enable)
    {
        log_space_check_path_.clear();
        RCLCPP_INFO(rclcpp::get_logger("RosOutput"),
                    "LIO CSV logging disabled: ros_output.log_enable=false");
        return;
    }

    std::error_code error;
    const auto log_root = std::filesystem::absolute(ros_output_log_file_path, error);
    if (error)
    {
        RCLCPP_ERROR(rclcpp::get_logger("RosOutput"), "Failed to resolve LIO log directory %s: %s",
                     ros_output_log_file_path.c_str(), error.message().c_str());
        return;
    }
    const auto log_dir = log_root.lexically_normal() / makeCurrentTimeString();
    initLogFiles((log_dir / "lio_info_log.csv").string(), (log_dir / "lio_state_log.csv").string(),
                 (log_dir / "Odometry_to_base_link_log.csv").string());
}

void RosOutput::initLogFiles(const std::string &info_log_path, const std::string &state_log_path,
                             const std::string &base_link_odom_log_path)
{
    const auto info_full_path = std::filesystem::path(info_log_path);
    const auto state_full_path = std::filesystem::path(state_log_path);
    const auto base_link_odom_full_path = std::filesystem::path(base_link_odom_log_path);
    const auto current_log_dir = info_full_path.parent_path();
    log_space_check_path_ = current_log_dir.string();
    log_low_space_warned_ = false;
    log_space_check_failed_warned_ = false;
    info_log_schedule_ = CsvLogSchedule{};
    state_log_schedule_ = CsvLogSchedule{};
    odom_log_schedule_ = CsvLogSchedule{};

    std::error_code ec;
    std::filesystem::create_directories(current_log_dir, ec);
    if (ec)
    {
        RCLCPP_ERROR(rclcpp::get_logger("RosOutput"), "Failed to create LIO log directory %s: %s",
                     current_log_dir.string().c_str(), ec.message().c_str());
        return;
    }

    if (!hasEnoughLogStorage())
    {
        return;
    }

    // 只在启动时统计已有 CSV，运行时用三流当前位置累加，避免逐行遍历目录。
    log_existing_total_bytes_ = 0;
    const auto log_root = current_log_dir.parent_path().empty() ?
        std::filesystem::path(".") : current_log_dir.parent_path();
    auto entries = std::filesystem::recursive_directory_iterator(log_root, ec);
    const auto end = std::filesystem::recursive_directory_iterator();
    while (!ec && entries != end)
    {
        if (entries->path().extension() == ".csv" && entries->is_regular_file(ec))
        {
            const auto bytes = entries->file_size(ec);
            if (!ec) log_existing_total_bytes_ += bytes;
        }
        if (!ec) entries.increment(ec);
    }
    if (ec || log_existing_total_bytes_ >= log_max_total_bytes_)
    {
        RCLCPP_WARN(rclcpp::get_logger("RosOutput"),
                    "CSV logging not started: total storage limit reached or scan failed under %s: %s",
                    log_root.string().c_str(), ec ? ec.message().c_str() : "total CSV limit reached");
        return;
    }

    if (!openCsvLogFile(lio_info_log_file_, info_full_path) ||
        !openCsvLogFile(lio_state_log_file_, state_full_path) ||
        !openCsvLogFile(base_link_odom_log_file_, base_link_odom_full_path))
    {
        closeLogFiles();
        return;
    }

    RCLCPP_INFO(rclcpp::get_logger("RosOutput"),
                "LIO CSV directory: %s; files: lio_info_log.csv, lio_state_log.csv, "
                "Odometry_to_base_link_log.csv; sampling rate %.3f Hz",
                current_log_dir.string().c_str(), static_cast<double>(1e9L / log_period_ns_));

    // 输出表头
    if (lio_info_log_file_.is_open())
    {
        lio_info_log_file_
            << "stamp_sec,stamp_nsec,lidar_size,downsample_lidar_size,time_seq_size,imu_size,vel_size,time_diff_now_and_last,time_process,time_downsample,time_update,time_pub,time_map_increament,ivox_map_size,lidar_valid_points,lidar_update_batches,tracking_valid"
            << std::endl;
    }
    if (lio_state_log_file_.is_open())
    {
        lio_state_log_file_
            << "stamp_sec,stamp_nsec,cnt,vel_world_x,vel_world_y,vel_world_z,vel_body_x,vel_body_y,vel_body_z,acc_world_x,acc_world_y,acc_world_z,acc_body_x,acc_body_y,acc_body_z,acc_body_norm,pos_world_x,pos_world_y,pos_world_z,omega_body_x,omega_body_y,omega_body_z,gyro_bias_x,gyro_bias_y,gyro_bias_z,accel_bias_x,accel_bias_y,accel_bias_z,gravity_x,gravity_y,gravity_z,imu_accel_x,imu_accel_y,imu_accel_z,imu_gyro_x,imu_gyro_y,imu_gyro_z,imu_accel_norm"
            << std::endl;
    }
    if (base_link_odom_log_file_.is_open())
    {
        base_link_odom_log_file_
            << "stamp_sec,stamp_nsec,system_time_sec,system_time_nsec,pose_x,pose_y,pose_z,orientation_x,orientation_y,orientation_z,orientation_w,twist_linear_x,twist_linear_y,twist_linear_z,twist_angular_x,twist_angular_y,twist_angular_z"
            << std::endl;
    }
}

void RosOutput::shutdownRosInterfaces()
{
    static_tf_broadcaster_.reset();
    tf_broadcaster_ = nullptr;

    map_save_srv_.reset();

    pub_lio_state_.reset();
    pub_lio_info_.reset();
    pub_path_.reset();
    path_samples_.clear();
    pub_primary_lidar_odom_.reset();
    pub_imu_odom_.reset();
    pub_vehicle_odom_.reset();
    pub_gravity_aligned_odom_.reset();
    pub_accumulated_pointcloud_.reset();
    pub_primary_pointcloud_.reset();

    closeLogFiles();
}

void RosOutput::mapSaveCallback(const std_srvs::srv::Trigger::Request::ConstSharedPtr /*req*/,
                                std_srvs::srv::Trigger::Response::SharedPtr res)
{
    std::cout << "[RosOutput] Saving map to " << map_file_path << "..." << std::endl;

    if (pcd_save_en && pcl_wait_save_ && pcl_wait_save_->size() > 0)
    {
        if (saveToPcd(map_file_path))
        {
            res->success = true;
            res->message = "Map saved to " + map_file_path;
            std::cout << "[RosOutput] Map saved successfully with " << pcl_wait_save_->size()
                      << " points" << std::endl;
        }
        else
        {
            res->success = false;
            res->message = "Failed to save map to " + map_file_path;
        }
    }
    else
    {
        res->success = false;
        res->message = "Map save disabled or no points to save.";
        std::cerr << "[RosOutput] Map save failed: " << res->message << std::endl;
    }
}

bool RosOutput::saveToPcd(const std::string &file_path)
{
    std::lock_guard<std::mutex> lock(pcl_wait_mtx_);
    if (!pcl_wait_save_ || pcl_wait_save_->empty())
    {
        std::cerr << "[RosOutput] No map points to save." << std::endl;
        return false;
    }

    if (!ensureParentDirectory(file_path))
    {
        return false;
    }

    try
    {
        pcl::PCDWriter pcd_writer;
        pcd_writer.writeBinary(file_path, *pcl_wait_save_);
    }
    catch (const std::exception &ex)
    {
        std::cerr << "[RosOutput] Failed to save PCD to " << file_path << ": " << ex.what()
                  << std::endl;
        return false;
    }

    std::cout << "[RosOutput] Saved " << pcl_wait_save_->size() << " points to " << file_path
              << std::endl;
    return true;
}

size_t RosOutput::getPclWaitSaveSize() const
{
    std::lock_guard<std::mutex> lock(pcl_wait_mtx_);
    return pcl_wait_save_ ? pcl_wait_save_->size() : 0;
}

void RosOutput::publishPrimaryOdom(const nav_msgs::msg::Odometry &odom_imu, double timestamp)
{
    // 在发布副本中转换 twist，不改变随后 Vehicle 发布使用的内部滤波状态。
    nav_msgs::msg::Odometry odom_pl =
        transform_odom_to_new_frame(odom_imu, Lidar_R_wrt_IMU, Lidar_T_wrt_IMU);

    odom_pl.header.frame_id = world_frame;
    odom_pl.child_frame_id = lidar_frame;
    odom_pl.header.stamp = get_ros_time(timestamp);
    pub_primary_lidar_odom_->publish(odom_pl);

    nav_msgs::msg::Odometry imu_message =
        transform_odom_to_new_frame(odom_imu, M3D::Identity(), V3D::Zero());
    imu_message.header.frame_id = world_frame;
    imu_message.child_frame_id = imu_frame;
    imu_message.header.stamp = get_ros_time(timestamp);
    pub_imu_odom_->publish(imu_message);

    // // 发布 TF: world_frame -> livox_frame
    // if (tf_broadcaster_ != nullptr && *tf_broadcaster_ != nullptr)
    // {
    //     publishTF(odom_imu.pose.pose, odom_imu.header.stamp, world_frame, imu_frame);
    // }
}

void RosOutput::publishVehicleOdom(const nav_msgs::msg::Odometry &odom_imu, double timestamp)
{
    // base_link 与 IMU、雷达刚性连接，位姿由 IMU 里程计经 base_link 外参直接得到。
    nav_msgs::msg::Odometry odom_base_link_wrt_world =
        transform_odom_to_new_frame(odom_imu, Vehicle_R_wrt_IMU, Vehicle_T_wrt_IMU);
    odom_base_link_wrt_world.header.frame_id = world_frame;
    odom_base_link_wrt_world.child_frame_id = reference_frame;
    odom_base_link_wrt_world.header.stamp = get_ros_time(timestamp);

    pub_vehicle_odom_->publish(odom_base_link_wrt_world);
    writeBaseLinkOdomToLog(odom_base_link_wrt_world);

    // 发布 TF: world_frame -> base_link
    publishTF(odom_base_link_wrt_world.pose.pose, odom_base_link_wrt_world.header.stamp,
              world_frame, reference_frame);

    const auto gravity_odom =
        makeGravityAlignedOdometry(odom_base_link_wrt_world, gravity_reference_frame,
                                   gravity_aligned_position_variance_,
                                   gravity_aligned_linear_velocity_variance_);
    pub_gravity_aligned_odom_->publish(gravity_odom);
    publishTF(gravity_odom.pose.pose, gravity_odom.header.stamp, world_frame, gravity_reference_frame);
}

void RosOutput::publishPrimaryPointcloud(const PointCloudXYZI::Ptr &feats_down_world,
                                         const PointCloudXYZI::Ptr &discarded_points,
                                         double timestamp)
{
    if (!scan_pub_en && !pcd_save_en)
    {
        return;
    }

    auto laserCloudWorld = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
    copyPointCloudToPCL(feats_down_world, laserCloudWorld);
    copyPointCloudToPCL(discarded_points, laserCloudWorld);

    // 仅为定时增量发布收集本周期点云，关闭发布时不保留历史帧。
    if (accumulate_publish_en)
    {
        std::lock_guard<std::mutex> lock(acc_pub_mtx_);
        *cloud_world_accumulated_ += *laserCloudWorld;
        accumulated_timestamp_ = timestamp;
    }

    // 发布点云
    if (scan_pub_en)
    {

        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        laserCloudmsg.header.stamp = get_ros_time(timestamp);
        laserCloudmsg.header.frame_id = world_frame;
        pub_primary_pointcloud_->publish(laserCloudmsg);
    }

    // 地图保存逻辑
    if (pcd_save_en)
    {
        std::lock_guard<std::mutex> lock(pcl_wait_mtx_);
        *pcl_wait_save_ += *laserCloudWorld;

        scan_wait_num_++;
        if (pcl_wait_save_->size() > 0 && pcd_save_interval > 0 &&
            scan_wait_num_ >= pcd_save_interval)
        {
            pcd_index_++;
            std::string all_points_dir =
                std::string(ROOT_DIR) + "PCD/scans_" + std::to_string(pcd_index_) + ".pcd";

            std::cout << "[RosOutput] Current scan saved to " << all_points_dir << std::endl;
            if (ensureParentDirectory(all_points_dir))
            {
                try
                {
                    pcl::PCDWriter pcd_writer;
                    pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_);
                    pcl_wait_save_->clear();
                    scan_wait_num_ = 0;
                }
                catch (const std::exception &ex)
                {
                    std::cerr << "[RosOutput] Failed to save PCD to " << all_points_dir << ": "
                              << ex.what() << std::endl;
                }
            }
        }
    }
}

void RosOutput::publishPath(const geometry_msgs::msg::Pose &pose, double timestamp)
{
    // Preserve recent history for a late RViz subscriber. A time rewind starts a new path.
    if (!path_samples_.empty() && timestamp < path_samples_.back().timestamp)
        path_samples_.clear();
    if (!path_samples_.empty() && timestamp == path_samples_.back().timestamp)
        path_samples_.back().pose = pose;
    else
    {
        if (path_samples_.size() >= path_max_poses_)
            path_samples_.pop_front();
        path_samples_.push_back({timestamp, pose});
    }
    if (pub_path_->get_subscription_count() == 0 && pub_path_->get_intra_process_subscription_count() == 0)
        return;

    nav_msgs::msg::Path path;
    path.header.frame_id = world_frame;
    path.poses.reserve(path_samples_.size());
    for (const auto &sample : path_samples_)
    {
        geometry_msgs::msg::PoseStamped entry;
        entry.header.frame_id = world_frame;
        entry.header.stamp = get_ros_time(sample.timestamp);
        entry.pose = sample.pose;
        path.poses.emplace_back(std::move(entry));
    }
    path.header.stamp = path.poses.back().header.stamp;
    pub_path_->publish(path);
}

void RosOutput::publishAccumulatedMap(float filter_size)
{
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_to_pub(new pcl::PointCloud<pcl::PointXYZI>());
    double timestamp;

    {
        std::lock_guard<std::mutex> lock(acc_pub_mtx_);
        if (cloud_world_accumulated_->points.size() == 0)
            return;

        std::swap(cloud_to_pub, cloud_world_accumulated_);
        // 时间戳随有效点云一并移交，不能采用失配帧推进后的滤波时刻。
        timestamp = accumulated_timestamp_;
    }

    // DownSample before publish
    pcl::VoxelGrid<pcl::PointXYZI> downSizeAccumulate;
    downSizeAccumulate.setInputCloud(cloud_to_pub);
    downSizeAccumulate.setLeafSize(filter_size, filter_size, filter_size);
    downSizeAccumulate.filter(*cloud_to_pub);

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*cloud_to_pub, laserCloudmsg);
    laserCloudmsg.header.stamp = get_ros_time(timestamp);
    laserCloudmsg.header.frame_id = world_frame;
    pub_accumulated_pointcloud_->publish(laserCloudmsg);

    cloud_to_pub->clear();
}

void RosOutput::publishLioInfo(const point_lio_enhance::msg::LioInfo &info)
{

    pub_lio_info_->publish(info);
    writeLioInfoToLog(info);
}

void RosOutput::publishLioState(const point_lio_enhance::msg::LioState &state)
{

    pub_lio_state_->publish(state);
    writeLioStateToLog(state);
}

void RosOutput::closeLogFiles()
{
    if (lio_info_log_file_.is_open())
        lio_info_log_file_.close();
    if (lio_state_log_file_.is_open())
        lio_state_log_file_.close();
    if (base_link_odom_log_file_.is_open())
        base_link_odom_log_file_.close();
}

bool RosOutput::hasEnoughLogStorage()
{
    uintmax_t session_bytes = 0;
    for (auto *stream : {&lio_info_log_file_, &lio_state_log_file_, &base_link_odom_log_file_})
    {
        if (!stream->is_open()) continue;
        const auto offset = stream->tellp();
        if (offset < 0)
        {
            RCLCPP_WARN(rclcpp::get_logger("RosOutput"), "CSV write failed; closing session logs");
            closeLogFiles();
            return false;
        }
        session_bytes += static_cast<uintmax_t>(offset);
    }
    if (session_bytes >= log_max_session_bytes_ ||
        log_existing_total_bytes_ + session_bytes >= log_max_total_bytes_)
    {
        RCLCPP_WARN(rclcpp::get_logger("RosOutput"),
                    "CSV capacity reached; closing session logs and retaining files: session=%ju bytes, total=%ju bytes",
                    session_bytes, log_existing_total_bytes_ + session_bytes);
        closeLogFiles();
        return false;
    }
    if (log_space_check_path_.empty())
    {
        return true;
    }

    std::error_code ec;
    const auto space_info = std::filesystem::space(log_space_check_path_, ec);
    if (ec || space_info.capacity == 0)
    {
        if (!log_space_check_failed_warned_)
        {
            RCLCPP_WARN(rclcpp::get_logger("RosOutput"),
                        "Skip log write: failed to check free storage under %s: %s",
                        log_space_check_path_.c_str(),
                        ec ? ec.message().c_str() : "invalid capacity");
            log_space_check_failed_warned_ = true;
        }
        return false;
    }

    const auto free_ratio =
        static_cast<double>(space_info.available) / static_cast<double>(space_info.capacity);
    if (free_ratio < kMinLogFreeSpaceRatio)
    {
        if (!log_low_space_warned_)
        {
            RCLCPP_WARN(rclcpp::get_logger("RosOutput"),
                        "Skip log write: free storage under %s is %.2f%%, below %.2f%%",
                        log_space_check_path_.c_str(), free_ratio * 100.0,
                        kMinLogFreeSpaceRatio * 100.0);
            log_low_space_warned_ = true;
        }
        return false;
    }

    log_low_space_warned_ = false;
    return true;
}

bool RosOutput::sampleCsvLog(const builtin_interfaces::msg::Time &stamp,
                             CsvLogSchedule &schedule)
{
    const int64_t stamp_ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    if (stamp_ns <= 0 || stamp.nanosec >= 1000000000U || stamp_ns == schedule.last_stamp_ns)
        return false;
    // 采样时间倒退时开启新的相位，避免等待旧时间线；相同时间戳从不重复写。
    const bool reset = schedule.last_stamp_ns < 0 || stamp_ns < schedule.last_stamp_ns;
    schedule.last_stamp_ns = stamp_ns;
    if (reset) schedule.next_stamp_ns = stamp_ns;
    if (stamp_ns < schedule.next_stamp_ns) return false;
    // 按固定相位前进，跳过空时隙，单次调用最多写当前一行。
    schedule.next_stamp_ns = stamp_ns + log_period_ns_ -
        std::fmod(static_cast<long double>(stamp_ns) - schedule.next_stamp_ns, log_period_ns_);
    return hasEnoughLogStorage();
}

void RosOutput::writeLioInfoToLog(const point_lio_enhance::msg::LioInfo &info)
{
    if (!lio_info_log_file_.is_open() || !sampleCsvLog(info.header.stamp, info_log_schedule_))
        return;
    lio_info_log_file_ << info.header.stamp.sec << "," << info.header.stamp.nanosec << ","
                       << info.lidar_size << "," << info.downsample_lidar_size << ","
                       << info.time_seq_size << "," << info.imu_size << "," << info.vel_size << ","
                       << info.time_diff_now_and_last << "," << info.time_process << ","
                       << info.time_downsample << "," << info.time_update << "," << info.time_pub
                       << "," << info.time_map_increament << "," << info.ivox_map_size
                       << "," << info.lidar_valid_points << "," << info.lidar_update_batches
                       << "," << info.tracking_valid << std::endl;
}

void RosOutput::writeLioStateToLog(const point_lio_enhance::msg::LioState &state)
{
    if (!lio_state_log_file_.is_open() || !sampleCsvLog(state.header.stamp, state_log_schedule_))
        return;
    lio_state_log_file_ << state.header.stamp.sec << "," << state.header.stamp.nanosec << ","
                        << state.cnt << "," << state.vel_world[0] << "," << state.vel_world[1]
                        << "," << state.vel_world[2] << "," << state.vel_body[0] << ","
                        << state.vel_body[1] << "," << state.vel_body[2] << ","
                        << state.acc_world[0] << "," << state.acc_world[1] << ","
                        << state.acc_world[2] << "," << state.acc_body[0] << ","
                        << state.acc_body[1] << "," << state.acc_body[2] << ","
                        << state.acc_body_norm << "," << state.pos_world[0] << ","
                        << state.pos_world[1] << "," << state.pos_world[2] << ","
                        << state.omega_body[0] << "," << state.omega_body[1] << ","
                        << state.omega_body[2] << "," << state.gyro_bias[0] << ","
                        << state.gyro_bias[1] << "," << state.gyro_bias[2] << ","
                        << state.accel_bias[0] << "," << state.accel_bias[1] << ","
                        << state.accel_bias[2] << "," << state.gravity[0] << "," << state.gravity[1]
                        << "," << state.gravity[2] << "," << state.imu_accel[0] << ","
                        << state.imu_accel[1] << "," << state.imu_accel[2] << ","
                        << state.imu_gyro[0] << "," << state.imu_gyro[1] << "," << state.imu_gyro[2]
                        << "," << state.imu_accel_norm << std::endl;
}

void RosOutput::writeBaseLinkOdomToLog(const nav_msgs::msg::Odometry &odom)
{
    if (!base_link_odom_log_file_.is_open() || !sampleCsvLog(odom.header.stamp, odom_log_schedule_))
        return;
    writeOdometryToStream(base_link_odom_log_file_, odom);
}

void RosOutput::publishStaticTF(const M3D &R_child_wrt_parent, const V3D &T_child_wrt_parent,
                                const std::string &parent_frame, const std::string &child_frame)
{
    if (static_tf_broadcaster_ == nullptr)
    {
        return;
    }

    Eigen::Quaterniond q_child_wrt_parent(R_child_wrt_parent);
    q_child_wrt_parent.normalize();

    geometry_msgs::msg::TransformStamped static_transform;
    static_transform.header.stamp = rclcpp::Clock().now();
    static_transform.header.frame_id = parent_frame;
    static_transform.child_frame_id = child_frame;

    static_transform.transform.translation.x = T_child_wrt_parent.x();
    static_transform.transform.translation.y = T_child_wrt_parent.y();
    static_transform.transform.translation.z = T_child_wrt_parent.z();

    static_transform.transform.rotation.w = q_child_wrt_parent.w();
    static_transform.transform.rotation.x = q_child_wrt_parent.x();
    static_transform.transform.rotation.y = q_child_wrt_parent.y();
    static_transform.transform.rotation.z = q_child_wrt_parent.z();

    static_tf_broadcaster_->sendTransform(static_transform);

    RCLCPP_INFO(rclcpp::get_logger("RosOutput"), "Published static TF: %s -> %s [%.3f, %.3f, %.3f]",
                parent_frame.c_str(), child_frame.c_str(), T_child_wrt_parent.x(),
                T_child_wrt_parent.y(), T_child_wrt_parent.z());
}

void RosOutput::publishTF(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp,
                          const std::string &frame_id, const std::string &child_frame_id)
{
    if (tf_broadcaster_ == nullptr || *tf_broadcaster_ == nullptr)
    {
        return;
    }

    geometry_msgs::msg::TransformStamped transform_stamped;
    transform_stamped.header.stamp = stamp;
    transform_stamped.header.frame_id = frame_id;
    transform_stamped.child_frame_id = child_frame_id;

    transform_stamped.transform.translation.x = pose.position.x;
    transform_stamped.transform.translation.y = pose.position.y;
    transform_stamped.transform.translation.z = pose.position.z;
    transform_stamped.transform.rotation = pose.orientation;

    (*tf_broadcaster_)->sendTransform(transform_stamped);
}
