#pragma once

#include "point_lio_enhance/parameters.h"
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>

class RosOutput {
public:
    void init(std::shared_ptr<rclcpp::Node>&, std::unique_ptr<tf2_ros::TransformBroadcaster>*);
    void publishVehicleOdom(const nav_msgs::msg::Odometry&, double);
    void publishStatus(double stamp, bool tracking, int batches, double duration_ms,
                       bool aid_enabled, uint64_t received, uint64_t aided, uint64_t rejected);
    void shutdownRosInterfaces();
private:
    void publishTF(const geometry_msgs::msg::Pose&, const rclcpp::Time&,
                   const std::string&, const std::string&);
    void publishStaticTF(const M3D&, const V3D&, const std::string&, const std::string&);
    std::unique_ptr<tf2_ros::TransformBroadcaster>* tf_broadcaster_{nullptr};
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_vehicle_odom_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
    int64_t epoch_ns_{0};
};
