#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <mutex>
#include <atomic>
#include <fstream>
#include <string>

#include "point_lio_enhance/msg/lio_info.hpp"
#include "point_lio_enhance/msg/lio_state.hpp"
#include "point_lio_enhance/output_utils.h"
#include "point_lio_enhance/Estimator.h"

/**
 * @brief ROS 发布器封装类，负责所有 LIO 系统的 ROS 消息发布
 */
class RosOutput
{
  public:
    RosOutput() = default;
    ~RosOutput() = default;

    /**
     * @brief 初始化所有 Publisher
     * @param node ROS2 节点
     * @param tf_br TF broadcaster (optional, 如果为 nullptr 则不发布动态 TF)
     */
    void init(std::shared_ptr<rclcpp::Node> &node,
              std::unique_ptr<tf2_ros::TransformBroadcaster> *tf_br = nullptr);

    /**
     * @brief 初始化日志文件
     */
    void initLogFiles(const std::string &info_log_path, const std::string &state_log_path,
                      const std::string &base_link_odom_log_path);

    /**
     * @brief 地图保存服务回调
     */
    void mapSaveCallback(const std_srvs::srv::Trigger::Request::ConstSharedPtr req,
                         std_srvs::srv::Trigger::Response::SharedPtr res);
    bool saveToPcd(const std::string &file_path);
    size_t getPclWaitSaveSize() const;

    // =========================================================================
    // odom发布接口
    // =========================================================================

    /**
     * @brief 发布雷达里程计和IMU odom
     * @param odom_imu 内部滤波状态载体，pose 和 linear 在 world，angular 在 IMU
     * @param timestamp 时间戳
     */
    void publishPrimaryOdom(const nav_msgs::msg::Odometry &odom_imu, double timestamp);

    /**
     * @brief 发布 base_link 里程计，并发布 world_frame -> base_link 动态 TF
     * @param odom_imu 内部滤波状态载体，pose 和 linear 在 world，angular 在 IMU
     * @param timestamp 时间戳
     */
    void publishVehicleOdom(const nav_msgs::msg::Odometry &odom_imu, double timestamp);

    /**
     * @brief 发布雷达点云（包含地图保存逻辑）
     * @param feats_down_world 世界坐标系下的特征点云
     * @param discarded_points 丢弃的点云
     * @param timestamp 时间戳
     */
    void publishPrimaryPointcloud(const PointCloudXYZI::Ptr &feats_down_world,
                                  const PointCloudXYZI::Ptr &discarded_points, double timestamp);

    /**
     * @brief 发布累积点云 (用于定时器回调)
     * @param timestamp 时间戳
     * @param filter_size 体素滤波器尺寸
     */
    void publishAccumulatedMap(float filter_size);

    // Suppression also discards queued incremental cloud; accepted historical PCD stays intact.
    void setLocalizationValid(bool valid);
    void publishPath(const geometry_msgs::msg::Pose &pose, double timestamp);
    // =========================================================================
    // LIO 信息发布接口
    // =========================================================================

    void publishLioInfo(const point_lio_enhance::msg::LioInfo &info);
    void publishLioState(const point_lio_enhance::msg::LioState &state);
    void shutdownRosInterfaces();

  private:
    struct CsvLogSchedule
    {
        int64_t last_stamp_ns = -1;
        long double next_stamp_ns = 0;
    };
    bool sampleCsvLog(const builtin_interfaces::msg::Time &stamp, CsvLogSchedule &schedule);
    void closeLogFiles();
    bool hasEnoughLogStorage();
    void writeLioInfoToLog(const point_lio_enhance::msg::LioInfo &info);
    void writeLioStateToLog(const point_lio_enhance::msg::LioState &state);
    void writeBaseLinkOdomToLog(const nav_msgs::msg::Odometry &odom);

    // =========================================================================
    // TF 发布接口
    // =========================================================================

    // 发布静态 TF（parent_frame -> child_frame），参数为 child_wrt_parent
    void publishStaticTF(const M3D &R_child_wrt_parent, const V3D &T_child_wrt_parent,
                         const std::string &parent_frame, const std::string &child_frame);

    // 发布动态 TF
    void publishTF(const geometry_msgs::msg::Pose &pose, const rclcpp::Time &stamp,
                   const std::string &frame_id, const std::string &child_frame_id);

  private:
    // 点云 Publishers
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_primary_pointcloud_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_accumulated_pointcloud_;

    // 里程计 Publishers
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_vehicle_odom_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_gravity_aligned_odom_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_imu_odom_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_primary_lidar_odom_;
    // 启动时读取的 world XYZ 固定先验，仅用于 gravity_aligned 输出。
    V3D gravity_aligned_position_variance_ = V3D::Zero();
    V3D gravity_aligned_linear_velocity_variance_ = V3D::Zero();

    // 轨迹 Publisher
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;

    // LIO 信息 Publishers
    rclcpp::Publisher<point_lio_enhance::msg::LioInfo>::SharedPtr pub_lio_info_;
    rclcpp::Publisher<point_lio_enhance::msg::LioState>::SharedPtr pub_lio_state_;

    // TF Broadcaster
    std::unique_ptr<tf2_ros::TransformBroadcaster> *tf_broadcaster_ = nullptr;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_ = nullptr;

    // 内部状态
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_world_accumulated_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr pcl_wait_save_;
    std::mutex acc_pub_mtx_;
    std::atomic<bool> localization_valid_{true};
    double accumulated_timestamp_ = 0.0; // 与累计点云由 acc_pub_mtx_ 一同保护。
    mutable std::mutex pcl_wait_mtx_; // 保护 pcl_wait_save_
    nav_msgs::msg::Path path_;

    // 地图保存相关
    int scan_wait_num_;
    int pcd_index_;

    // Map Save Service
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr map_save_srv_;

    // 日志文件
    std::ofstream lio_info_log_file_;
    std::ofstream lio_state_log_file_;
    std::ofstream base_link_odom_log_file_;
    std::string log_space_check_path_;
    bool log_low_space_warned_ = false;
    bool log_space_check_failed_warned_ = false;
    double log_max_session_bytes_ = 64.0 * 1024.0 * 1024.0;
    double log_max_total_bytes_ = 512.0 * 1024.0 * 1024.0;
    uintmax_t log_existing_total_bytes_ = 0;
    // 三个输出独立选择真实样本；采样时隙固定相位，漏掉的时隙不补行。
    long double log_period_ns_ = 200000000.0L;
    CsvLogSchedule info_log_schedule_, state_log_schedule_, odom_log_schedule_;
};
