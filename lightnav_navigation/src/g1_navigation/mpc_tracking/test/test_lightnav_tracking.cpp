// ROS messages in an isolated domain with no SDK, sensors, or actuator publisher.
#define G1_FORWARD_NODE_TEST
#include "../src/forward_path_tracking_node.cpp"

#include <geometry_msgs/msg/pose2_d.hpp>

#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

struct ForwardNodeTestPeer {
  static void require(bool condition, const char *message) {
    if (!condition) throw std::runtime_error(message);
  }

  static void run() {
    using Command = plan_interfaces::msg::CmdVelOri;
    using Cancel = plan_interfaces::srv::CancelLightNavTracking;
    auto node = std::make_shared<ForwardPathNode>();
    auto observer = std::make_shared<rclcpp::Node>("lightnav_execution_observer");
    std::vector<Command> commands;
    std::vector<std::string> statuses;
    auto command_sub = observer->create_subscription<Command>("/g1/cmd_vel_ori", 100,
      [&](Command::ConstSharedPtr command) {commands.push_back(*command);});
    auto status_sub = observer->create_subscription<std_msgs::msg::String>("/g1/controller/status", 100,
      [&](std_msgs::msg::String::ConstSharedPtr status) {statuses.push_back(status->data);});
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(observer);
    const auto pump = [&](std::chrono::milliseconds duration) {
      const auto end = ForwardPathNode::Clock::now() + duration;
      do {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      } while (ForwardPathNode::Clock::now() < end);
    };
    const auto deadline = ForwardPathNode::Clock::now() + std::chrono::seconds(2);
    while ((command_sub->get_publisher_count() == 0 || status_sub->get_publisher_count() == 0) &&
           ForwardPathNode::Clock::now() < deadline) pump(std::chrono::milliseconds(10));
    require(command_sub->get_publisher_count() && status_sub->get_publisher_count(), "observer not discovered");

    const auto makePath = [&](std::uint64_t generation, double x, double y) {
      plan_interfaces::msg::MincoTrajectory trajectory;
      trajectory.header.frame_id = "g1_base_link";
      trajectory.header.stamp = node->now();
      trajectory.goal_id = std::to_string(generation);
      trajectory.navigation_session = "lightnav";
      trajectory.navigation_generation = generation;
      trajectory.waypoint_dt_s = 0.25;
      geometry_msgs::msg::Pose2D point;
      point.x = x;
      point.y = y;
      point.theta = 0.1;
      trajectory.waypoints.push_back(point);
      return trajectory;
    };
    const auto receive = [&] {pump(std::chrono::milliseconds(30));};

    auto first = makePath(1, 3.0, 1.0);
    node->onTrajectory(first);
    receive();
    require(node->tracker_.hasPath() && !commands.empty() && commands.back().v_x > 0 &&
            commands.back().v_y > 0 && commands.back().v_yaw == 0 &&
            std::abs(std::hypot(commands.back().v_x, commands.back().v_y) - 1.2) < 1e-9,
            "relative diagonal path did not start without GoalPose or odometry");

    auto invalid = makePath(2, 1.0, 0.0);
    invalid.header.frame_id = "map";
    node->onTrajectory(invalid);
    node->tick();
    receive();
    require(node->navigation_generation_ == 1 && commands.back().v_x > 0,
            "invalid replacement stopped the active path");

    auto next = makePath(2, 0.0, -1.2);
    node->onTrajectory(next);
    node->started_ = ForwardPathNode::Clock::now() - std::chrono::milliseconds(450);
    node->tick();
    receive();
    require(node->navigation_generation_ == 2 && commands.back().v_x == 0 && commands.back().v_y == 0 &&
            commands.back().v_yaw < 0, "replacement did not turn before moving");
    node->started_ = ForwardPathNode::Clock::now() - std::chrono::milliseconds(2100);
    node->tick();
    receive();
    require(std::abs(commands.back().v_x - 1.2) < 1e-9 && std::abs(commands.back().v_y) < 1e-9 &&
            commands.back().v_yaw == 0, "replacement did not walk forward after the turn");
    node->onTrajectory(first);
    require(node->navigation_generation_ == 2, "delayed packet replaced newer motion");

    Cancel::Request cancel;
    cancel.through_generation = 2;
    cancel.session_id = "another";
    Cancel::Response reply;
    node->cancelPath(cancel, reply);
    require(!reply.stopped && node->tracker_.hasPath(), "another session cancelled active motion");

    cancel.session_id = "lightnav";
    node->cancelPath(cancel, reply);
    receive();
    require(reply.stopped && !node->tracker_.hasPath() && commands.back().v_x == 0 &&
            commands.back().v_y == 0 && commands.back().v_yaw == 0, "explicit cancel did not send zero");
    node->onTrajectory(makePath(2, 2, 0));
    require(!node->tracker_.hasPath(), "late cancelled generation recreated motion");

    node->onTrajectory(makePath(3, 1.2, 0));
    node->cancelPath(cancel, reply);
    require(reply.stopped && node->tracker_.hasPath(), "older cancelling generation stopped current motion");
    node->started_ -= std::chrono::milliseconds(1200);
    node->tick();
    receive();
    require(!node->tracker_.hasPath() && commands.back().v_x == 0 &&
            commands.back().v_y == 0 && commands.back().v_yaw == 0 &&
            !statuses.empty() && statuses.back().find("\"reason\":\"trajectory_elapsed\"") != std::string::npos,
            "time-based completion status or stop missing");
    std::cout << "open-loop trajectory and scoped stop checks passed\n";
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    ForwardNodeTestPeer::run();
  } catch (...) {
    rclcpp::shutdown();
    throw;
  }
  rclcpp::shutdown();
}
