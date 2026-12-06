#include "point_lio_enhance/ros_output.h"
#include "point_lio_enhance/output_utils.h"
#include "point_lio_enhance/Estimator.h"
#include <sstream>

void RosOutput::init(std::shared_ptr<rclcpp::Node>& node,
                     std::unique_ptr<tf2_ros::TransformBroadcaster>* broadcaster)
{
    tf_broadcaster_ = broadcaster;
    pub_vehicle_odom_ = node->create_publisher<nav_msgs::msg::Odometry>(odom_topic, rclcpp::SensorDataQoS());
    status_ = node->create_publisher<std_msgs::msg::String>("/g1/localization/status", 5);
    epoch_ns_ = node->now().nanoseconds();
    static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node);
    publishStaticTF(Lidar_R_wrt_IMU, Lidar_T_wrt_IMU, imu_frame, lidar_frame);
    publishStaticTF(IMU_R_wrt_Vehicle, IMU_T_wrt_Vehicle, reference_frame, imu_frame);
    publishStatus(0, false, 0, 0, vel_en, 0, 0, 0);
}

void RosOutput::publishStatus(double stamp, bool tracking, int batches, double duration_ms,
                              bool aid_enabled, uint64_t received, uint64_t aided, uint64_t rejected)
{
    std::ostringstream report;
    report.precision(17);
    report << std::boolalpha << R"({"epoch_ns":)" << epoch_ns_ << R"(,"stamp_s":)" << stamp
           << R"(,"tracking":)" << tracking << R"(,"matched_batches":)" << batches
           << R"(,"processing_ms":)" << duration_ms << R"(,"aid_enabled":)" << aid_enabled
           << R"(,"aid_received":)" << received << R"(,"aid_fused":)" << aided << R"(,"aid_rejected":)" << rejected << "}";
    std_msgs::msg::String message;
    message.data = report.str();
    status_->publish(message);
}

void RosOutput::shutdownRosInterfaces()
{
    status_.reset();
    pub_vehicle_odom_.reset();
    static_tf_broadcaster_.reset();
    tf_broadcaster_ = nullptr;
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


    // 发布 TF: world_frame -> base_link
    publishTF(odom_base_link_wrt_world.pose.pose, odom_base_link_wrt_world.header.stamp,
              world_frame, reference_frame);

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
