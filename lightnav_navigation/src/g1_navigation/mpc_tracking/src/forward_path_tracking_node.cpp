#include "mpc_tracking/forward_tracker.hpp"

#include <plan_interfaces/msg/cmd_vel_ori.hpp>
#include <plan_interfaces/msg/minco_trajectory.hpp>
#include <plan_interfaces/navigation_identity.hpp>
#include <plan_interfaces/srv/cancel_light_nav_tracking.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>

class ForwardPathNode : public rclcpp::Node {
public:
  explicit ForwardPathNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
  : Node("forward_path_tracking", options) {
    cmd_pub_ = create_publisher<plan_interfaces::msg::CmdVelOri>("/g1/cmd_vel_ori", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/g1/controller/status", 10);
    traj_sub_ = create_subscription<plan_interfaces::msg::MincoTrajectory>("/minco_trajectory", 10,
      [this](plan_interfaces::msg::MincoTrajectory::ConstSharedPtr path) {onTrajectory(*path);});
    cancel_ = create_service<plan_interfaces::srv::CancelLightNavTracking>("/g1/navigation/lightnav_cancel",
      [this](const std::shared_ptr<plan_interfaces::srv::CancelLightNavTracking::Request> request,
             std::shared_ptr<plan_interfaces::srv::CancelLightNavTracking::Response> response) {
        cancelPath(*request, *response);
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this] {tick();});
  }

private:
  friend struct ForwardNodeTestPeer;
  using Clock = std::chrono::steady_clock;
  static constexpr const char *kBodyFrame = "g1_base_link";

  void onTrajectory(const plan_interfaces::msg::MincoTrajectory &msg) {
    const auto fence = cancelled_.find(msg.navigation_session);
    const bool standalone_turn = msg.turn_angle_rad != 0.0;
    if (msg.header.frame_id != kBodyFrame || msg.goal_id.empty() ||
        (fence != cancelled_.end() && msg.navigation_generation <= fence->second) ||
        (!standalone_turn && last_turn_completed_stamp_ns_ &&
         msg.observation_capture_stamp_ns <= last_turn_completed_stamp_ns_)) return;

    if (tracker_.hasPath()) {
      // Check the current phase even if the timer has not published it yet.
      const auto current = tracker_.sample(elapsed());
      if (current.turning || current.turn_completed) return;
    }

    auto gate = identity_gate_;
    if (!gate.accept(msg.navigation_session, msg.navigation_generation, msg.header.stamp.sec,
                     msg.header.stamp.nanosec, now().nanoseconds())) return;

    std::vector<g1_forward::Waypoint> waypoints;
    waypoints.reserve(msg.waypoints.size());
    for (const auto &point : msg.waypoints) waypoints.push_back({point.x, point.y, point.theta});
    const bool accepted = standalone_turn ? (waypoints.empty() && tracker_.setTurn(msg.turn_angle_rad)) :
                                           tracker_.setPath(waypoints, msg.waypoint_dt_s);
    if (!accepted) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Rejected invalid LightNav trajectory");
      return;
    }

    identity_gate_ = std::move(gate);
    navigation_session_ = msg.navigation_session;
    navigation_goal_id_ = msg.goal_id;
    navigation_generation_ = msg.navigation_generation;
    reason_ = "waypoint_tracking";
    last_status_ = {};
    started_ = Clock::now();
    output_ = tracker_.sample(0.0);
    publish();
  }

  void cancelPath(const plan_interfaces::srv::CancelLightNavTracking::Request &request,
                  plan_interfaces::srv::CancelLightNavTracking::Response &response) {
    if (request.session_id.empty() || request.session_id.size() > 128) {
      response.reason = "invalid_session";
      return;
    }
    auto &fence = cancelled_[request.session_id];
    fence = std::max(fence, request.through_generation);
    if (tracker_.hasPath() && navigation_session_ != request.session_id) {
      response.reason = "different_session_active";
      return;
    }
    response.stopped = true;
    if (tracker_.hasPath() && navigation_generation_ > fence) {
      response.reason = "older_generations_cancelled";
      return;
    }

    output_ = {};
    finish("lightnav_cancelled");
    publish();
    response.reason = reason_;
  }

  void tick() {
    if (tracker_.hasPath()) {
      const bool was_turning = output_.turning;
      output_ = tracker_.sample(elapsed());
      if (output_.turn_completed) {
        last_turn_completed_stamp_ns_ = rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds();
        finish("turn_completed");
      } else if (output_.finished) {
        finish("trajectory_elapsed");
      } else if (was_turning != output_.turning) {
        last_status_ = {};
      }
    }
    publish();
  }

  double elapsed() const {
    return std::chrono::duration<double>(Clock::now() - started_).count();
  }

  void finish(const char *reason) {
    tracker_.clear();
    reason_ = reason;
    last_status_ = {};
  }

  void publish() {
    plan_interfaces::msg::CmdVelOri command;
    command.header.stamp = now();
    command.header.frame_id = kBodyFrame;
    command.v_x = output_.vx;
    command.v_y = output_.vy;
    command.v_yaw = output_.yaw_rate;
    command.ori_yaw = output_.reference_yaw;
    command.map_session_id = navigation_session_;
    command.goal_id = navigation_goal_id_;
    command.generation = navigation_generation_;
    cmd_pub_->publish(command);

    const auto instant = Clock::now();
    if (instant - last_status_ < std::chrono::milliseconds(100)) return;
    last_status_ = instant;
    const bool active = tracker_.hasPath();
    std::ostringstream json;
    json << "{\"session_id\":" << std::quoted(navigation_session_)
         << ",\"generation\":" << navigation_generation_
         << ",\"has_goal\":" << (active ? "true" : "false")
         << ",\"has_path\":" << (active ? "true" : "false")
         << ",\"mode\":" << std::quoted(active ? "tracking" : "stopped")
         << ",\"phase\":" << std::quoted(active ? (output_.turning ? "turning" : "walking") : "idle")
         << ",\"reason\":" << std::quoted(reason_)
         << ",\"turn_completed_stamp_ns\":" << last_turn_completed_stamp_ns_
         << ",\"progress_m\":" << output_.progress
         << ",\"reference_yaw\":" << output_.reference_yaw
         << ",\"command_vx_m_s\":" << output_.vx
         << ",\"command_vy_m_s\":" << output_.vy
         << ",\"command_yaw_rad_s\":" << output_.yaw_rate
         << ",\"speed_limit_m_s\":" << g1_forward::kPlanarSpeed << "}";
    std_msgs::msg::String status;
    status.data = json.str();
    status_pub_->publish(status);
  }

  g1_forward::Tracker tracker_;
  g1_forward::Output output_;
  plan_interfaces::NavigationIdentityGate identity_gate_;
  std::unordered_map<std::string, std::uint64_t> cancelled_;
  std::string navigation_session_, navigation_goal_id_, reason_{"waiting_for_trajectory"};
  std::uint64_t navigation_generation_{0};
  std::uint64_t last_turn_completed_stamp_ns_{0};
  Clock::time_point started_, last_status_;

  rclcpp::Service<plan_interfaces::srv::CancelLightNavTracking>::SharedPtr cancel_;
  rclcpp::Publisher<plan_interfaces::msg::CmdVelOri>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<plan_interfaces::msg::MincoTrajectory>::SharedPtr traj_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#ifndef G1_FORWARD_NODE_TEST
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ForwardPathNode>());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("forward_path_tracking"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
#endif
