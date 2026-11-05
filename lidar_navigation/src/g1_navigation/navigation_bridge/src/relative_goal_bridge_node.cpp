#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "plan_interfaces/msg/relative_goal.hpp"
#include "plan_interfaces/msg/relative_goal_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "navigation_bridge/relative_goal.hpp"

namespace rg = navigation_bridge::relative_goal;

class RelativeGoalBridge : public rclcpp::Node
{
public:
  RelativeGoalBridge() : Node("relative_goal_bridge")
  {
    rg::Config config;
    config.world_frame = parameter("world_frame", config.world_frame, "Odometry parent and output goal frame.");
    config.body_frame = parameter("body_frame", config.body_frame, "Odometry child and relative request frame; x forward, y left.");
    config.history_s = parameter("history_s", config.history_s, "ROS-time history duration in seconds; must cover request_max_age_s.");
    config.request_max_age_s = parameter("request_max_age_s", config.request_max_age_s, "Maximum ROS age of reference observation in seconds.");
    config.match_tolerance_s = parameter("match_tolerance_s", config.match_tolerance_s, "Maximum absolute time distance to nearest odometry sample in seconds.");
    config.future_tolerance_s = parameter("future_tolerance_s", config.future_tolerance_s, "Allowed ROS timestamp lead in seconds, from 0 to 1.");
    config.wait_s = parameter("wait_s", config.wait_s, "Steady-clock deadline in seconds for history to cover a request.");
    config.odom_timeout_s = parameter("odom_timeout_s", config.odom_timeout_s, "Maximum odometry source age and steady arrival gap in seconds.");
    config.max_gap_s = parameter("max_gap_s", config.max_gap_s, "Maximum consecutive odometry ROS timestamp gap in seconds before history is reset.");
    config.history_capacity = capacity("history_capacity", config.history_capacity, "Maximum stored odometry samples, at least 2.");
    config.pending_capacity = capacity("pending_capacity", config.pending_capacity, "Maximum pending requests; overflow receives a rejection.");
    config.id_capacity = capacity("id_capacity", config.id_capacity, "Maximum unique IDs per node lifetime; full table rejects new IDs, preserving deduplication.");
    output_observation_stamp_ = parameter("output_observation_stamp", false, "Preserve request observation stamp on world goal for queue cancellation fencing; classic queue launch only.");
    world_frame_ = config.world_frame;
    core_ = std::make_unique<rg::Bridge>(config);
    const auto odom_topic = parameter("odom_topic", std::string("/Odometry_to_base_link"), "Source nav_msgs/Odometry with ROS observation timestamps.");
    const auto input_topic = parameter("input_topic", std::string("/g1/relative_goal"), "RelativeGoal request topic, reliable depth 10.");
    const auto output_topic = parameter("output_topic", std::string("/g1/goal_pose"), "Resolved world PoseStamped topic, reliable depth 10.");
    const auto result_topic = parameter("result_topic", std::string("/g1/relative_goal/result"), "RelativeGoalResult acknowledgement topic, reliable depth 10.");
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(output_topic, 10);
    result_pub_ = create_publisher<plan_interfaces::msg::RelativeGoalResult>(result_topic, 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic, rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        const auto &p = msg->pose.pose.position;
        const auto &q = msg->pose.pose.orientation;
        core_->odometry({stamp(msg->header.stamp), msg->header.frame_id, msg->child_frame_id,
          p.x,p.y,p.z,q.x,q.y,q.z,q.w}, now().nanoseconds(), steady());
        publishResults();
      });
    request_sub_ = create_subscription<plan_interfaces::msg::RelativeGoal>(input_topic, 10,
      [this](plan_interfaces::msg::RelativeGoal::ConstSharedPtr msg) {
        core_->submit({stamp(msg->header.stamp),msg->header.frame_id,msg->request_id,
          msg->x,msg->y,msg->delta_yaw},now().nanoseconds(),steady());
        publishResults();
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
      core_->tick(now().nanoseconds(),steady());
      publishResults();
    });
  }

private:
  template<class T> T parameter(const std::string &name, T value, const std::string &description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    return declare_parameter<T>("relative_goal."+name,value,descriptor);
  }
  std::size_t capacity(const std::string &name, std::size_t value, const std::string &description)
  {
    auto result = parameter<std::int64_t>(name,static_cast<std::int64_t>(value),description);
    if (result <= 0 || result > 1000000) throw std::invalid_argument(name+" must be within 1..1000000");
    return static_cast<std::size_t>(result);
  }
  static rg::Stamp stamp(const builtin_interfaces::msg::Time &time)
  {
    if (time.sec < 0 || time.nanosec >= 1000000000U) return 0;
    return static_cast<rg::Stamp>(time.sec)*1000000000LL + time.nanosec;
  }
  static double steady()
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  void publishResults()
  {
    for (const auto &result : core_->takeResults()) {
      plan_interfaces::msg::RelativeGoalResult message;
      message.header.stamp = now();
      message.header.frame_id = world_frame_;
      message.request_id = result.request.id;
      message.reference_stamp = rclcpp::Time(result.request.stamp);
      message.matched_odom_stamp = rclcpp::Time(result.matched_stamp);
      message.accepted = result.accepted;
      message.reason = result.reason;
      if (result.accepted) {
        message.goal.header = message.header;
        if (output_observation_stamp_) message.goal.header.stamp = message.reference_stamp;
        message.goal.pose.position.x = result.x;
        message.goal.pose.position.y = result.y;
        message.goal.pose.position.z = result.z;
        message.goal.pose.orientation.z = std::sin(result.yaw/2);
        message.goal.pose.orientation.w = std::cos(result.yaw/2);
        goal_pub_->publish(message.goal);
      }
      result_pub_->publish(message);
    }
  }
  std::unique_ptr<rg::Bridge> core_;
  std::string world_frame_;
  bool output_observation_stamp_{false};
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<plan_interfaces::msg::RelativeGoalResult>::SharedPtr result_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<plan_interfaces::msg::RelativeGoal>::SharedPtr request_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc,char **argv)
{
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<RelativeGoalBridge>());
  rclcpp::shutdown();
  return 0;
}
