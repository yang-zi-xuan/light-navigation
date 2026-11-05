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

#pragma once

#include <rog_map/prob_map.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <utils/common_lib.hpp>
#include <tbb/global_control.h>
// #include <dynamic_reconfigure/server.h>
// #include <rog_map/VizConfig.h>
#include <utils/visual_utils.hpp>
#include <rclcpp/callback_group.hpp>

namespace rog_map
{
using namespace std;

typedef pcl::PointXYZI PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZIN;

class ROGMap : public ProbMap
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    typedef shared_ptr<ROGMap> Ptr;

    ROGMap(const rclcpp::Node::SharedPtr &nh);

    ~ROGMap() = default;

    bool isLineFree(const Vec3f &start_pt, const Vec3f &end_pt, const double &max_dis = 999999,
                    const vec_Vec3i &neighbor_list = vec_Vec3i{}) const;

    bool isLineFree(const Vec3f &start_pt, const Vec3f &end_pt, Vec3f &free_local_goal,
                    const double &max_dis = 999999,
                    const vec_Vec3i &neighbor_list = vec_Vec3i{}) const;

    bool isLineFree(const Vec3f &start_pt, const Vec3f &end_pt, const bool &use_inf_map = false,
                    const bool &use_unk_as_occ = false) const;

    void updateMap(const PointCloud &cloud, const Pose &pose);

    RobotState getRobotState() const;

  private:
    // 回归测试直接覆盖真实输入交接与地图更新，不建立第二套快照实现。
    friend class ROGMapInputTestPeer;

    rclcpp::Node::SharedPtr nh_;

    tf2_ros::TransformBroadcaster br_map_ego_;

    rclcpp::CallbackGroup::SharedPtr callback_group_subscriber_main_process_;
    rclcpp::CallbackGroup::SharedPtr callback_group_subscriber_visualization_;
    rclcpp::CallbackGroup::SharedPtr callback_group_subscriber_realtime_msg_;

    RobotState robot_state_;

    std::mutex update_timer_lock;
    int64_t occupancy_source_stamp_ns_{0}; // Protected with map update/export, ROS sample time.
    Vec3f fusion_grid_position_{Vec3f::Zero()};
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr fusion_grid_pub_;
    bool fusion_grid_enabled_{false};
    double fusion_grid_min_height_{-0.5}, fusion_grid_max_height_{0.5};
    std::chrono::steady_clock::time_point last_fusion_grid_export_{};
    void publishFusionGrid();
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ray_evidence_pub_;
    std::chrono::steady_clock::time_point ray_evidence_last_sent_{};
    int64_t ray_evidence_last_stamp_ns_{0};
    int64_t lidar_source_stamp_ns_{0}; // Under rc_.update_lock; zero means no valid ray origin.
    sensor_msgs::msg::PointCloud2 makeRayEvidence(int64_t stamp_ns);

    struct ROSCallback
    {
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_lidar;
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub;
        std::atomic<int> unfinished_frame_cnt{0};
        Pose pc_pose;
        Pose pc_lidar_pose;
        PointCloud pc;
        int64_t pc_stamp_ns{0}; // Latest pending cloud observation time, under update_lock.
        bool pc_ray_origin_valid{false};
        rclcpp::TimerBase::SharedPtr update_timer;
        std::mutex update_lock;
    } rc_;

    struct VisualizeMap
    {
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr occ_pub, unknown_pub,
            frontier_pub, esdf_pub, esdf_neg_pub, esdf_occ_pub,
            update_points_pub, update_points_sub_pub;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr mkr_arr_pub;
        visualization_msgs::msg::MarkerArray mkr_arr;
        rclcpp::TimerBase::SharedPtr viz_timer;
        struct VizCfg
        {
            // dynamic_reconfigure::Server<rog_map::VizConfig> vizcfgserver;
            // dynamic_reconfigure::Server<rog_map::VizConfig>::CallbackType callback_func;
            bool use_body_center{false};
            Vec3f box_min, box_max;
        } vizcfg;
    } vm_;

    std::ofstream time_log_file_, map_info_log_file_;

    // TBB线程池控制 - 必须作为成员变量保证生命周期，放在最后确保正确的初始化顺序
    tbb::global_control tbb_thread_limit;

    void updateRobotState(const Pose &pose);
    void updateRobotState_Lidar(const Pose &pose);

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom_msg);
    void odom_lidarCallback(const nav_msgs::msg::Odometry::SharedPtr odom_msg);

    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr cloud_msg);

    void updateCallback();

    void vecEVec3fToPC2(const vec_E<Vec3f> &points, sensor_msgs::msg::PointCloud2 &cloud);

    void vizCallback();

    // void VizCfgCallback(rog_map::VizConfig &config, uint32_t level);
};
}
