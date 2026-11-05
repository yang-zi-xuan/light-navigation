/**
* This file is part of ROG-Map
*
* Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong, <mars.hku.hk>
* Developed by Yunfan REN <renyf at connect dot hku dot hk>
* for more information see <https://github.com/hku-mars/ROG-Map>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* ROG-Map is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ROG-Map is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with ROG-Map. If not, see <http://www.gnu.org/licenses/>.
*/

#include "rog_map/rog_map.h"
#include <cstring>

using namespace rog_map;
namespace {
bool finiteRayOrigin(double value) {
    uint64_t bits;std::memcpy(&bits,&value,sizeof(bits));
    return (bits & UINT64_C(0x7ff0000000000000)) != UINT64_C(0x7ff0000000000000);
}
}

ROGMap::ROGMap(const rclcpp::Node::SharedPtr &nh)
    : nh_(nh), br_map_ego_(nh), tbb_thread_limit(tbb::global_control::max_allowed_parallelism,
                                                 rog_map::Config(nh).tbb_max_thread_global)
{
    RCLCPP_INFO(nh_->get_logger(), "ROGMap init start");

    cfg_ = rog_map::Config(nh);
    initProbMap();
    ray_evidence_pub_ = nh_->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/rog_map/ray_evidence",rclcpp::SensorDataQoS().keep_last(1));

    map_info_log_file_.open(DEBUG_FILE_DIR("rm_info_log.csv"), std::ios::out | std::ios::trunc);
    time_log_file_.open(DEBUG_FILE_DIR("rm_performance_log.csv"), std::ios::out | std::ios::trunc);

    vm_.vizcfg.use_body_center = true;
    vm_.vizcfg.box_min = -cfg_.visualization_range / 2;
    vm_.vizcfg.box_max = cfg_.visualization_range / 2;

    // vm_.vizcfg.callback_func = std::bind(&ROGMap::VizCfgCallback, this, std::placeholders::_1, std::placeholders::_2);
    // vm_.vizcfg.vizcfgserver.setCallback(vm_.vizcfg.callback_func);

    robot_state_.p = cfg_.fix_map_origin;
    robot_state_.lidar_p = cfg_.fix_map_origin;
    robot_state_.lidar_q = Quatf::Identity();

    if (cfg_.map_sliding_en)
    {
        mapSliding(Vec3f(0, 0, 0));
    }
    else
    {
        /// if disable map sliding, fix map origin to (0,0,0)
        /// update the local map bound as
        local_map_bound_min_d_ = -cfg_.half_map_size_d + cfg_.fix_map_origin;
        local_map_bound_max_d_ = cfg_.half_map_size_d + cfg_.fix_map_origin;
        mapSliding(cfg_.fix_map_origin);
        vm_.vizcfg.box_min += cfg_.fix_map_origin;
        vm_.vizcfg.box_max += cfg_.fix_map_origin;
    }

    // declare Subscription options for callback run in different thread
    callback_group_subscriber_main_process_ = nh_->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive); // 更改为可并行执行
    // 导出共用可视化缓存；一次发布尚未结束时不重入下一次导图。
    callback_group_subscriber_visualization_ =
        nh_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    callback_group_subscriber_realtime_msg_ =
        nh_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    auto sub_opt_main_process = rclcpp::SubscriptionOptions();
    sub_opt_main_process.callback_group = callback_group_subscriber_main_process_;
    auto sub_opt_visualization = rclcpp::SubscriptionOptions();
    sub_opt_visualization.callback_group = callback_group_subscriber_visualization_;
    auto sub_opt_realtime_msg = rclcpp::SubscriptionOptions();
    sub_opt_realtime_msg.callback_group = callback_group_subscriber_realtime_msg_;

    /// Initialize visualization module
    fusion_grid_enabled_ = nh_->declare_parameter("fusion_grid_enabled", false);
    fusion_grid_min_height_ = nh_->declare_parameter("fusion_grid_min_height", -0.5);
    fusion_grid_max_height_ = nh_->declare_parameter("fusion_grid_max_height", 0.5);
    if (fusion_grid_enabled_)
        fusion_grid_pub_ = nh_->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/g1/navigation/local_grid", rclcpp::QoS(1).transient_local());
    if (cfg_.visualization_en)
    {
        vm_.occ_pub = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("rog_map/occ",
                                                                           rclcpp::SensorDataQoS());
        vm_.unknown_pub = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("rog_map/unk", 10);
        // 当前迁移的 ProbMap 只维护原始占据。规划间距由下游 SDF 和 GCOPTER 处理。

        if (cfg_.frontier_extraction_en)
        {
            vm_.frontier_pub =
                nh_->create_publisher<sensor_msgs::msg::PointCloud2>("rog_map/frontier", 10);
        }

        if (cfg_.esdf_en)
        {
            vm_.esdf_pub = nh_->create_publisher<sensor_msgs::msg::PointCloud2>("rog_map/esdf", 10);
            vm_.esdf_neg_pub =
                nh_->create_publisher<sensor_msgs::msg::PointCloud2>("rog_map/esdf/neg", 10);
            vm_.esdf_occ_pub =
                nh_->create_publisher<sensor_msgs::msg::PointCloud2>("rog_map/esdf/occ", 10);
        }

        if (cfg_.viz_time_rate > 0)
        {
            vm_.viz_timer = nh_->create_wall_timer(
                std::chrono::duration<double>(1.0 / cfg_.viz_time_rate),
                std::bind(&ROGMap::vizCallback, this), callback_group_subscriber_visualization_);
        }
    }
    vm_.mkr_arr_pub =
        nh_->create_publisher<visualization_msgs::msg::MarkerArray>("rog_map/map_bound", 10);

    if (cfg_.ros_callback_en)
    {
        rc_.odom_sub = nh_->create_subscription<nav_msgs::msg::Odometry>(
            cfg_.odom_topic, rclcpp::SensorDataQoS(),
            std::bind(&ROGMap::odomCallback, this, std::placeholders::_1), sub_opt_realtime_msg);
        rc_.odom_sub_lidar = nh_->create_subscription<nav_msgs::msg::Odometry>(
            cfg_.odom_lidar_topic, rclcpp::SensorDataQoS(),
            std::bind(&ROGMap::odom_lidarCallback, this, std::placeholders::_1),
            sub_opt_realtime_msg);
        rc_.cloud_sub = nh_->create_subscription<sensor_msgs::msg::PointCloud2>(
            cfg_.cloud_topic, rclcpp::SensorDataQoS(),
            std::bind(&ROGMap::cloudCallback, this, std::placeholders::_1), sub_opt_realtime_msg);
        rc_.update_timer = nh_->create_wall_timer(std::chrono::milliseconds(1),
                                                  std::bind(&ROGMap::updateCallback, this),
                                                  callback_group_subscriber_main_process_);
    }

    writeMapInfoToLog(map_info_log_file_);
    map_info_log_file_.close();
    for (int i = 0; i < (int)(time_consuming_name_.size()); i++)
    {
        time_log_file_ << time_consuming_name_[i];
        if (i != (int)(time_consuming_name_.size()) - 1)
        {
            time_log_file_ << ", ";
        }
    }
    time_log_file_ << endl;

    if (cfg_.load_pcd_en)
    {
        string pcd_path = cfg_.pcd_name;
        PointCloud::Ptr pcd_map(new PointCloud);
        if (pcl::io::loadPCDFile(pcd_path, *pcd_map) == -1)
        {
            cout << RED << "Load pcd file failed!" << RESET << endl;
            exit(-1);
        }
        Pose cur_pose;
        cur_pose.first = Vec3f(0, 0, 0);
        updateOccPointCloud(*pcd_map);
        esdf_map_->updateESDF3D(robot_state_.p);
        cout << BLUE << " -- [ROGMap]Load pcd file success with " << pcd_map->size() << " pts."
             << RESET << endl;
        map_empty_ = false;
    }
}

bool ROGMap::isLineFree(const rog_map::Vec3f &start_pt, const rog_map::Vec3f &end_pt,
                        const bool &use_inf_map, const bool &use_unk_as_occ) const
{
    if (start_pt.array().isNaN().any() || end_pt.array().isNaN().any())
    {
        cout << RED << " -- [ROGMap] Call isLineFree with NaN in start or end pt, return false."
             << RESET << endl;
        return false;
    }
    raycaster::RayCaster raycaster;
    if (use_inf_map)
    {
        RCLCPP_ERROR(nh_->get_logger(), "Inflated-map query is unavailable in this ProbMap snapshot");
        return false;
    }
    raycaster.setResolution(cfg_.resolution);
    Vec3f ray_pt;
    raycaster.setInput(start_pt, end_pt);
    while (raycaster.step(ray_pt))
    {
        if (!use_unk_as_occ)
        {
            // allow both unk and free
            if (isOccupied(ray_pt))
            {
                return false;
            }
        }
        else
        {
            // only allow known free
            if (!isKnownFree(ray_pt))
            {
                return false;
            }
        }
    }
    return true;
}

bool ROGMap::isLineFree(const Vec3f &start_pt, const Vec3f &end_pt, const double &max_dis,
                        const vec_Vec3i &neighbor_list) const
{
    raycaster::RayCaster raycaster;
    raycaster.setResolution(cfg_.resolution);
    Vec3f ray_pt;
    raycaster.setInput(start_pt, end_pt);
    while (raycaster.step(ray_pt))
    {
        if (max_dis > 0 && (ray_pt - start_pt).norm() > max_dis)
        {
            return false;
        }

        if (neighbor_list.empty())
        {
            if (isOccupied(ray_pt))
            {
                return false;
            }
        }
        else
        {
            Vec3i ray_pt_id_g;
            posToGlobalIndex(ray_pt, ray_pt_id_g);
            for (const auto &nei : neighbor_list)
            {
                Vec3i shift_tmp = ray_pt_id_g + nei;
                if (isOccupied(shift_tmp))
                {
                    return false;
                }
            }
        }
    }
    return true;
}

bool ROGMap::isLineFree(const Vec3f &start_pt, const Vec3f &end_pt, Vec3f &free_local_goal,
                        const double &max_dis, const vec_Vec3i &neighbor_list) const
{
    raycaster::RayCaster raycaster;
    raycaster.setResolution(cfg_.resolution);
    Vec3f ray_pt;
    raycaster.setInput(start_pt, end_pt);
    free_local_goal = start_pt;
    while (raycaster.step(ray_pt))
    {
        free_local_goal = ray_pt;
        if (max_dis > 0 && (ray_pt - start_pt).norm() > max_dis)
        {
            return false;
        }

        if (neighbor_list.empty())
        {
            if (isOccupied(ray_pt))
            {
                return false;
            }
        }
        else
        {
            Vec3i ray_pt_id_g;
            posToGlobalIndex(ray_pt, ray_pt_id_g);
            for (const auto &nei : neighbor_list)
            {
                Vec3i shift_tmp = ray_pt_id_g + nei;
                if (isOccupied(shift_tmp))
                {
                    return false;
                }
            }
        }
    }
    free_local_goal = end_pt;
    return true;
}

void ROGMap::updateMap(const PointCloud &cloud, const Pose &pose)
{
    TimeConsuming ssss("sss", false);
    if (cfg_.ros_callback_en)
    {
        std::cout << RED << "ROS callback is enabled, can not insert map from updateMap API."
                  << RESET << std::endl;
        return;
    }

    if (cloud.empty())
    {
        static int local_cnt = 0;
        if (local_cnt++ > 100)
        {
            cout << YELLOW << "No cloud input, please check the input topic." << RESET << endl;
            local_cnt = 0;
        }
        return;
    }

    updateRobotState(pose);
    updateProbMap(cloud, pose, pose);

    writeTimeConsumingToLog(time_log_file_);
}

RobotState ROGMap::getRobotState() const
{
    return robot_state_;
}

void ROGMap::updateRobotState(const Pose &pose)
{
    // RCLCPP_INFO(nh_->get_logger(), "Update robot pose: (%.2f, %.2f, %.2f)", pose.first.x(), pose.first.y(), pose.first.z());
    robot_state_.p = pose.first;
    robot_state_.q = pose.second;
    // 初始化
    if (!robot_state_.rcv)
    {
        robot_state_.lidar_q = pose.second;
    }
    robot_state_.rcv_time = nh_->now().seconds();
    robot_state_.rcv = true;
    robot_state_.yaw = get_yaw_from_quaternion<double>(pose.second);

    updateLocalBox(pose.first);
}

void ROGMap::updateRobotState_Lidar(const Pose &pose)
{
    robot_state_.lidar_p = pose.first;
    robot_state_.lidar_q = pose.second;
    // RCLCPP_INFO(nh_->get_logger(), "Update primary lidar pose: (%.2f, %.2f, %.2f)", pose.first.x(), pose.first.y(), pose.first.z());
}

void ROGMap::odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom_msg)
{
    std::lock_guard<std::mutex> lck(rc_.update_lock);
    updateRobotState(std::make_pair(
        Vec3f(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y,
              odom_msg->pose.pose.position.z),
        Quatf(odom_msg->pose.pose.orientation.w, odom_msg->pose.pose.orientation.x,
              odom_msg->pose.pose.orientation.y, odom_msg->pose.pose.orientation.z)));

    // geometry_msgs::msg::TransformStamped transformStamped;
    // transformStamped.header.stamp = nh_->now();
    // transformStamped.header.frame_id = "map";
    // transformStamped.child_frame_id = "drone";
    // transformStamped.transform.translation.x = odom_msg->pose.pose.position.x;
    // transformStamped.transform.translation.y = odom_msg->pose.pose.position.y;
    // transformStamped.transform.translation.z = odom_msg->pose.pose.position.z;
    // transformStamped.transform.rotation.x = odom_msg->pose.pose.orientation.x;
    // transformStamped.transform.rotation.y = odom_msg->pose.pose.orientation.y;
    // transformStamped.transform.rotation.z = odom_msg->pose.pose.orientation.z;
    // transformStamped.transform.rotation.w = odom_msg->pose.pose.orientation.w;
    // br_map_ego_.sendTransform(transformStamped);
}

void ROGMap::odom_lidarCallback(const nav_msgs::msg::Odometry::SharedPtr odom_msg)
{
    std::lock_guard<std::mutex> lck(rc_.update_lock);
    const auto &p=odom_msg->pose.pose.position;
    const auto stamp=rclcpp::Time(odom_msg->header.stamp).nanoseconds();
    if (odom_msg->header.frame_id != "map" || stamp<=lidar_source_stamp_ns_ ||
        !finiteRayOrigin(p.x) || !finiteRayOrigin(p.y) || !finiteRayOrigin(p.z)) return;
    lidar_source_stamp_ns_=stamp;
    updateRobotState_Lidar(std::make_pair(
        Vec3f(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y,
              odom_msg->pose.pose.position.z),
        Quatf(odom_msg->pose.pose.orientation.w, odom_msg->pose.pose.orientation.x,
              odom_msg->pose.pose.orientation.y, odom_msg->pose.pose.orientation.z)));
}

void ROGMap::cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr cloud_msg)
{
    if (cloud_msg->header.frame_id != "map" || rclcpp::Time(cloud_msg->header.stamp).nanoseconds() <= 0)
        return;
    std::lock_guard<std::mutex> lck(rc_.update_lock);
    if (!robot_state_.rcv)
    {
        return;
    }
    double cbk_t = nh_->now().seconds();
    if (cbk_t - robot_state_.rcv_time > cfg_.odom_timeout)
    {
        std::cout << YELLOW << " -- [ROS] Odom timeout, skip cloud callback." << RESET << std::endl;
        return;
    }
    pcl::fromROSMsg(*cloud_msg, rc_.pc); // 更新点云copy位置
    rc_.pc_stamp_ns = rclcpp::Time(cloud_msg->header.stamp).nanoseconds();
    // RCLCPP_INFO(nh_->get_logger(), "Received primary cloud callback with %zu points", rc_.pc.size());
    rc_.pc_pose = std::make_pair(robot_state_.p, robot_state_.q);
    rc_.pc_lidar_pose = std::make_pair(robot_state_.lidar_p, robot_state_.lidar_q);
    rc_.pc_ray_origin_valid = lidar_source_stamp_ns_>0 &&
        std::abs((rc_.pc_stamp_ns-lidar_source_stamp_ns_)*1e-9)<=cfg_.odom_timeout;
    rc_.unfinished_frame_cnt++;
    map_empty_ = false;
}

void ROGMap::updateCallback()
{
    if (map_empty_)
    {
        static double last_print_t = nh_->now().seconds();
        double cur_t = nh_->now().seconds();
        if (cfg_.ros_callback_en && (cur_t - last_print_t > 1.0))
        {
            // std::cout << YELLOW << " -- [ROG WARN] No point cloud input, check the topic name." << RESET << std::endl;
            RCLCPP_WARN(nh_->get_logger(), "Main No point cloud input, check the topic name.");
            last_print_t = cur_t;
        }
        return;
    }
    PointCloud temp_pc;
    Pose temp_pose;
    Pose temp_lidar_pose;
    int received_frames;
    int64_t source_stamp_ns;
    bool ray_origin_valid;
    {
        std::lock_guard<std::mutex> lck(rc_.update_lock);
        // 等待槽只有最新一帧。一次取走快照，避免为已覆盖的点云执行空回调。
        received_frames = rc_.unfinished_frame_cnt.exchange(0);
        if (received_frames == 0)
            return;
        temp_pc.swap(rc_.pc);
        temp_pose = rc_.pc_pose;
        temp_lidar_pose = rc_.pc_lidar_pose;
        source_stamp_ns = rc_.pc_stamp_ns;
        ray_origin_valid=rc_.pc_ray_origin_valid;
    }
    if (received_frames > 1)
        RCLCPP_WARN_THROTTLE(nh_->get_logger(), *nh_->get_clock(), 2000,
                            "Processing latest cloud; %d pending input frames were replaced",
                            received_frames - 1);

    sensor_msgs::msg::PointCloud2 evidence;
    bool evidence_ready=false;
    {
        // Exported occupancy and its observation time must describe one completed update.
        std::lock_guard<std::mutex> snapshot_lock(update_timer_lock);
        const auto current=std::chrono::steady_clock::now();
        collect_ray_evidence_ = ray_origin_valid && ray_evidence_pub_->get_subscription_count() > 0 &&
            source_stamp_ns > ray_evidence_last_stamp_ns_ &&
            std::chrono::duration<double>(current-ray_evidence_last_sent_).count() >=
                1.0/cfg_.ray_evidence_max_rate_hz;
        if (updateProbMap(temp_pc, temp_pose, temp_lidar_pose))
        {
            occupancy_source_stamp_ns_ = source_stamp_ns;
            fusion_grid_position_ = temp_pose.first;
            if (collect_ray_evidence_)
            {
                evidence=makeRayEvidence(source_stamp_ns);
                evidence_ready=true;
                ray_evidence_last_stamp_ns_=source_stamp_ns;
                ray_evidence_last_sent_=current;
            }
        }
        collect_ray_evidence_=false;
    }
    if (evidence_ready) ray_evidence_pub_->publish(evidence);
    writeTimeConsumingToLog(time_log_file_);

    // RCLCPP_INFO(nh_->get_logger(), "Finished update callback with primary Lidar data, pc size: %zu", temp_pc.size());
}

sensor_msgs::msg::PointCloud2 ROGMap::makeRayEvidence(int64_t stamp_ns)
{
    // Only this processed scan contributes evidence. Cached occupancy, fading,
    // map sliding and absent returns never manufacture observed free space.
    std::vector<Vec3f> free_centers;
    free_centers.reserve(std::min(frame_ray_hashes_.size(),static_cast<size_t>(cfg_.ray_evidence_max_free)));
    for (const int hash : frame_ray_hashes_)
    {
        if (free_centers.size() >= static_cast<size_t>(cfg_.ray_evidence_max_free)) break;
        if (frame_hit_mask_[hash] || !isKnownFree(occupancy_buffer_[hash])) continue;
        Vec3f center; hashIdToPos(hash,center); free_centers.push_back(center);
    }
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id="map"; msg.header.stamp=rclcpp::Time(stamp_ns);
    msg.height=1; msg.width=frame_hit_centers_.size()+free_centers.size();
    msg.point_step=16; msg.row_step=msg.width*msg.point_step;
    msg.is_bigendian=false; msg.is_dense=true;
    for (int i=0;i<4;++i)
    {
        sensor_msgs::msg::PointField field;
        field.name=i==0?"x":i==1?"y":i==2?"z":"evidence";
        field.offset=i*4; field.count=1;
        field.datatype=i==3?sensor_msgs::msg::PointField::UINT8:sensor_msgs::msg::PointField::FLOAT32;
        msg.fields.push_back(field);
    }
    msg.data.resize(msg.row_step,0);
    size_t index=0;
    const auto append=[&](const Vec3f &point,uint8_t kind)
    {
        auto *dest=msg.data.data()+16*index++;
        for(int axis=0;axis<3;++axis)
        {
            const float value=point[axis]; std::memcpy(dest+4*axis,&value,sizeof(value));
        }
        dest[12]=kind;
    };
    for (const auto &point:frame_hit_centers_) append(point,1);
    for (const auto &point:free_centers) append(point,0);
    return msg;
}

void ROGMap::vecEVec3fToPC2(const vec_E<Vec3f> &points, sensor_msgs::msg::PointCloud2 &cloud)
{
    // 原有实现已移至 visual_utils.hpp::rog_map::vecEVec3fToPC2，在此委托调用
    rog_map::vecEVec3fToPC2(points, cloud, "map");
    cloud.header.stamp = nh_->now();

    // old version
    // // 设置header信息
    // pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
    // pcl_cloud.resize(points.size());
    // for (long unsigned int i = 0; i < points.size(); i++) {
    //     pcl_cloud[i].x = static_cast<float>(points[i][0]);
    //     pcl_cloud[i].y = static_cast<float>(points[i][1]);
    //     pcl_cloud[i].z = static_cast<float>(points[i][2]);
    // }
    // pcl::toROSMsg(pcl_cloud, cloud);
    // cloud.header.stamp = nh_->now();
    // cloud.header.frame_id = "map";
}

void ROGMap::publishFusionGrid()
{
    if (!fusion_grid_enabled_ || !fusion_grid_pub_ || fusion_grid_pub_->get_subscription_count() == 0)
        return;
    const auto steady_now = std::chrono::steady_clock::now();
    if (steady_now - last_fusion_grid_export_ < std::chrono::seconds(1))
        return;
    nav_msgs::msg::OccupancyGrid grid;
    {
        std::lock_guard<std::mutex> snapshot_lock(update_timer_lock);
        if (occupancy_source_stamp_ns_ <= 0 || map_empty_)
            return;
        const double r = getResolution();
        // Export the native map's full XY extent, including unknown borders.
        // Do not apply a second robot-centred +/-6 m crop to the rolling map.
        Vec3f low = local_map_bound_min_d_;
        Vec3f high = local_map_bound_max_d_;
        low.z() = fusion_grid_position_.z() + fusion_grid_min_height_;
        high.z() = fusion_grid_position_.z() + fusion_grid_max_height_;
        const double requested_low = low.z(), requested_high = high.z();
        boundBoxByLocalMap(low, high);
        const bool full_height = low.z() <= requested_low + r*.1 && high.z() >= requested_high - r*.1;
        const int ix0 = local_map_bound_min_i_.x();
        const int iy0 = local_map_bound_min_i_.y();
        const int iz0 = static_cast<int>(std::ceil(low.z()/r));
        const int nx = local_map_bound_max_i_.x()-ix0+1;
        const int ny = local_map_bound_max_i_.y()-iy0+1;
        const int iz1 = static_cast<int>(std::floor(high.z()/r));
        if (nx <= 0 || ny <= 0 || iz1 < iz0)
            return;
        grid.header.frame_id = "map";
        grid.header.stamp = rclcpp::Time(occupancy_source_stamp_ns_);
        grid.info.resolution = r;
        grid.info.width = nx;
        grid.info.height = ny;
        grid.info.origin.position.x = (ix0-.5)*r;
        grid.info.origin.position.y = (iy0-.5)*r;
        grid.info.origin.orientation.w = 1.0;
        grid.data.assign(static_cast<size_t>(nx)*ny, -1);
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x)
            {
                bool occupied = false, free = full_height;
                for (int z = iz0; z <= iz1; ++z)
                {
                    const Vec3f point((ix0+x)*r, (iy0+y)*r, z*r);
                    occupied |= isOccupied(point);
                    free &= isKnownFree(point);
                    if (occupied) break;
                }
                grid.data[static_cast<size_t>(y)*nx+x] = occupied ? 100 : (free ? 0 : -1);
            }
    }
    last_fusion_grid_export_ = steady_now;
    fusion_grid_pub_->publish(grid);
}

void ROGMap::vizCallback()
{
    publishFusionGrid();
    TimeConsuming ssss("vizCallback", false);

    if (!cfg_.visualization_en)
    {
        return;
    }
    if (map_empty_)
    {
        return;
    }
    Vec3f box_min, box_max;

    // if use dynamic reconfigure
    if (cfg_.use_dynamic_reconfigure)
    {
        box_min = vm_.vizcfg.box_min;
        box_max = vm_.vizcfg.box_max;

        // if use body center
        if (vm_.vizcfg.use_body_center)
        {
            box_min += robot_state_.p;
            box_max += robot_state_.p;
        }
    }
    else
    {
        box_max = robot_state_.p + cfg_.visualization_range / 2;
        box_min = robot_state_.p - cfg_.visualization_range / 2;
    }
    boundBoxByLocalMap(box_min, box_max);
    if ((box_max - box_min).minCoeff() <= 0)
    {
        cout << RED << " -- [ROGMap] Visualization range is too small." << RESET << endl;
        return;
    }

    if (cfg_.pub_unknown_map_en && vm_.unknown_pub->get_subscription_count() >= 1)
    {
        vec_E<Vec3f> unknown_map;
        boxSearch(box_min, box_max, UNKNOWN, unknown_map);
        sensor_msgs::msg::PointCloud2 cloud_msg;
        vecEVec3fToPC2(unknown_map, cloud_msg);
        cloud_msg.header.stamp = nh_->now();
        vm_.unknown_pub->publish(cloud_msg);
    }

    if (cfg_.frontier_extraction_en && vm_.frontier_pub->get_subscription_count() >= 1)
    {
        vec_E<Vec3f> frontier_map;
        boxSearch(box_min, box_max, FRONTIER, frontier_map);
        sensor_msgs::msg::PointCloud2 cloud_msg;
        vecEVec3fToPC2(frontier_map, cloud_msg);
        cloud_msg.header.stamp = nh_->now();
        vm_.frontier_pub->publish(cloud_msg);
    }

    vec_E<Vec3f> occ_map;
    sensor_msgs::msg::PointCloud2 cloud_msg;
    if (vm_.occ_pub->get_subscription_count() >= 1)
    {
        int64_t source_stamp;
        {
            // Wait for the committed map and source time. Skipping a contended
            // 200 ms timer tick leaves downstream observation freshness stale.
            // Conversion and DDS publication remain outside the map lock.
            std::lock_guard<std::mutex> snapshot_lock(update_timer_lock);
            boxSearch(box_min, box_max, OCCUPIED, occ_map);
            source_stamp = occupancy_source_stamp_ns_;
        }
        vecEVec3fToPC2(occ_map, cloud_msg);
        // A repeated visualization snapshot must not masquerade as a new observation.
        cloud_msg.header.stamp = rclcpp::Time(source_stamp);
        vm_.occ_pub->publish(cloud_msg);
    }

    /* visualize ESDF Map*/
    if (cfg_.esdf_en)
    {
        if (vm_.esdf_pub->get_subscription_count() >= 1)
        {
            esdf_map_->getPositiveESDFPC2(box_min, box_max, robot_state_.p.z() - 0.5, cloud_msg);
            cloud_msg.header.stamp = nh_->now();
            vm_.esdf_pub->publish(cloud_msg);
        }

        if (vm_.esdf_neg_pub->get_subscription_count() >= 1)
        {
            esdf_map_->getNegativeESDFPC2(box_min, box_max, robot_state_.p.z() - 0.5, cloud_msg);
            cloud_msg.header.stamp = nh_->now();
            vm_.esdf_neg_pub->publish(cloud_msg);
        }

#ifdef ESDF_MAP_DEBUG
        esdf_map_->getESDFOccPC2(box_min, box_max, cloud_msg);
        cloud_msg.header.stamp = nh_->now();
        vm_.esdf_occ_pub->publish(cloud_msg);
#endif
    }

    /* Publish visualization range */
    vm_.mkr_arr.markers.clear();
    visualizeBoundingBox(vm_.mkr_arr, box_min, box_max, "Visualization Range", Color::Purple());
    visualizeText(vm_.mkr_arr, "Visualization Range Text", "Visualization Range",
                  box_max + Vec3f(0, 0, 0.5), Color::Purple(), 0.6, 0);

    /* Publish local map range */
    Vec3f local_map_max(999, 999, 999), local_map_min(-999, -999, -999);
    boundBoxByLocalMap(local_map_min, local_map_max);
    visualizeBoundingBox(vm_.mkr_arr, local_map_min, local_map_max, "Local Map Range",
                         Color::Orange());
    visualizeText(vm_.mkr_arr, "Local Map Range Text", "Local Map Range",
                  local_map_max + Vec3f(0, 0, 1.0), Color::Orange(), 0.6, 0);

    /* Publish Ray-casting range */
    visualizeBoundingBox(vm_.mkr_arr, raycast_data_.cache_box_min, raycast_data_.cache_box_max,
                         "Updating Range", Color::Green());
    visualizeText(vm_.mkr_arr, "Updating Range Text", "Updating Range",
                  raycast_data_.cache_box_max + Vec3f(0, 0, 0.5), Color::Green(), 0.6, 0);

    /* Publish Local map origin */
    visualizePoint(vm_.mkr_arr, local_map_origin_d_, Color::Red(), "Local Map Origin", 0.2, 0);

    if (cfg_.esdf_en)
    {
        Vec3f esdf_box_max, esdf_box_min;
        esdf_map_->getUpdatedBbox(esdf_box_min, esdf_box_max);
        visualizeText(vm_.mkr_arr, "ESDF Map Text", "ESDF Map", esdf_box_max + Vec3f(0, 0, 1.0),
                      Color::Blue(), 0.6, 0);
        visualizeBoundingBox(vm_.mkr_arr, esdf_box_min, esdf_box_max, "ESDF Updating Range",
                             Color::Blue());
    }

    vm_.mkr_arr_pub->publish(vm_.mkr_arr);
}

// void ROGMap::VizCfgCallback(rog_map::VizConfig& config, uint32_t level) {
//     vm_.vizcfg.use_body_center = config.use_body_center;
//     vm_.vizcfg.box_min.x() = config.x_lower_bound;
//     vm_.vizcfg.box_min.y() = config.y_lower_bound;
//     vm_.vizcfg.box_min.z() = config.z_lower_bound;
//     vm_.vizcfg.box_max.x() = config.x_upper_bound;
//     vm_.vizcfg.box_max.y() = config.y_upper_bound;
//     vm_.vizcfg.box_max.z() = config.z_upper_bound;
// }
