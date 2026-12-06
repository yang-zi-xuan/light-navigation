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
      trajectory.observation_capture_stamp_ns = rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds();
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
    node->onTrajectory(makePath(3, 1.2, 0));
    require(node->navigation_generation_ == 2, "turn was replaced before the first timer sample");
    node->started_ = ForwardPathNode::Clock::now() - std::chrono::milliseconds(450);
    node->tick();
    receive();
    require(node->navigation_generation_ == 2 && commands.back().v_x == 0 && commands.back().v_y == 0 &&
            commands.back().v_yaw < 0, "replacement did not turn before moving");
    require(!statuses.empty() && statuses.back().find("\"phase\":\"turning\"") != std::string::npos,
            "active turn was not exposed in tracker status");
    node->onTrajectory(makePath(3, 1.2, 0));
    require(node->navigation_generation_ == 2 && node->tracker_.hasPath(), "active turn was replaced");
    node->started_ = ForwardPathNode::Clock::now() - std::chrono::milliseconds(2100);
    auto early_image = makePath(3, 1.2, 0);
    node->onTrajectory(early_image);
    require(node->navigation_generation_ == 2, "turn boundary was bypassed between timer samples");
    node->tick();
    receive();
    const auto turn_boundary = node->last_turn_completed_stamp_ns_;
    require(!node->tracker_.hasPath() && commands.back().v_x == 0 && commands.back().v_y == 0 &&
            commands.back().v_yaw == 0 && turn_boundary > 0 &&
            statuses.back().find("\"reason\":\"turn_completed\"") != std::string::npos &&
            statuses.back().find("\"generation\":2") != std::string::npos &&
            statuses.back().find("\"turn_completed_stamp_ns\":" + std::to_string(turn_boundary)) != std::string::npos,
            "turn completed without zero output and a fresh-image boundary status");
    node->onTrajectory(first);
    require(node->navigation_generation_ == 2, "delayed packet replaced newer motion");
    early_image.header.stamp = node->now();
    node->onTrajectory(early_image);
    require(!node->tracker_.hasPath(), "recent publication bypassed the image capture fence");
    auto equal_image = makePath(3, 1.2, 0);
    equal_image.navigation_session = "new_session";
    equal_image.observation_capture_stamp_ns = turn_boundary;
    node->onTrajectory(equal_image);
    require(!node->tracker_.hasPath(), "new session bypassed the image capture fence");

    node->onTrajectory(makePath(3, 1.2, 0));
    receive();
    require(node->tracker_.hasPath() && commands.back().v_x > 0 && commands.back().v_yaw == 0,
            "fresh post-turn image did not start a new walk");

    Cancel::Request cancel;
    cancel.through_generation = 3;
    cancel.session_id = "another";
    Cancel::Response reply;
    node->cancelPath(cancel, reply);
    require(!reply.stopped && node->tracker_.hasPath(), "another session cancelled active motion");

    cancel.session_id = "lightnav";
    node->cancelPath(cancel, reply);
    receive();
    require(reply.stopped && !node->tracker_.hasPath() && commands.back().v_x == 0 &&
            commands.back().v_y == 0 && commands.back().v_yaw == 0, "explicit cancel did not send zero");
    node->onTrajectory(makePath(3, 2, 0));
    require(!node->tracker_.hasPath(), "late cancelled generation recreated motion");

    node->onTrajectory(makePath(4, 1.2, 0));
    node->cancelPath(cancel, reply);
    require(reply.stopped && node->tracker_.hasPath(), "older cancelling generation stopped current motion");
    node->started_ -= std::chrono::milliseconds(1200);
    node->tick();
    receive();
    require(!node->tracker_.hasPath() && commands.back().v_x == 0 &&
            commands.back().v_y == 0 && commands.back().v_yaw == 0 &&
            !statuses.empty() && statuses.back().find("\"reason\":\"trajectory_elapsed\"") != std::string::npos,
            "time-based completion status or stop missing");

    node->onTrajectory(makePath(5, 0, 1.2));
    require(node->tracker_.hasPath() && node->output_.turning, "rotation for cancellation test did not start");
    cancel.through_generation = 5;
    node->cancelPath(cancel, reply);
    receive();
    require(reply.stopped && !node->tracker_.hasPath() && commands.back().v_yaw == 0 &&
            statuses.back().find("\"reason\":\"lightnav_cancelled\"") != std::string::npos,
            "explicit cancel did not interrupt a protected turn");

    auto standalone = makePath(6, 0, 0);
    standalone.observation_capture_stamp_ns = 0;
    standalone.waypoints.clear();
    standalone.turn_angle_rad = -0.7;
    standalone.waypoint_dt_s = 0.0;
    node->onTrajectory(standalone);
    require(node->tracker_.hasPath() && node->output_.turning, "standalone turn required an image");
    node->started_ -= std::chrono::milliseconds(450);
    node->tick();
    receive();
    require(commands.back().v_x == 0 && commands.back().v_y == 0 && commands.back().v_yaw < 0,
            "standalone turn issued translation or used the wrong sign");
    node->started_ -= std::chrono::seconds(2);
    node->tick();
    receive();
    require(!node->tracker_.hasPath() && commands.back().v_yaw == 0 &&
            node->last_turn_completed_stamp_ns_ > turn_boundary,
            "standalone turn did not stop and establish a new image boundary");
    std::cout << "open-loop trajectory, turn boundary and scoped stop checks passed\n";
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
