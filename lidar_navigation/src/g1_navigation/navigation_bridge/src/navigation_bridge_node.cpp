#include "navigation_bridge/command_converter.hpp"
#include "navigation_bridge/ipc_protocol.hpp"
#include "navigation_bridge/manual_step_core.hpp"

#include <algorithm>
#include <vector>
#include <cerrno>
#include <chrono>
#include <poll.h>
#include <random>
#include <sstream>
#include <sys/stat.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "plan_interfaces/msg/navigation_control.hpp"
#include "plan_interfaces/srv/cancel_navigation_goal.hpp"
#include "plan_interfaces/srv/manual_step.hpp"
#include "plan_interfaces/srv/query_navigation_goal.hpp"

namespace navigation_bridge
{

static std::int64_t steadyNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
static std::int64_t wallNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}
static std::uint64_t nonce()
{
  std::random_device random;
  const auto result = (static_cast<std::uint64_t>(random()) << 32U) ^ random();
  return result ? result : 1;
}
class UnixDatagramSender
{
public:
  explicit UnixDatagramSender(std::string path) : path_(std::move(path)), local_nonce_(nonce())
  {
    if (path_.empty() || path_.size() >= sizeof(sockaddr_un::sun_path))
      throw std::invalid_argument("Invalid IPC path");
    local_ = "/tmp/g1_nav_client_" + std::to_string(::getuid()) + "_" +
      std::to_string(::getpid()) + "_" + std::to_string(local_nonce_) + ".sock";
  }
  ~UnixDatagramSender() {closeSocket();}
  bool send(IpcCommand &packet)
  {
    packet.sequence = sequence_ = std::max(sequence_ + 1, static_cast<std::uint64_t>(steadyNs()));
    if (!ensureConnected()) return false;
    const auto size = ::send(fd_, &packet, sizeof(packet), MSG_DONTWAIT);
    if (size == static_cast<ssize_t>(sizeof(packet))) return true;
    if (errno != EAGAIN && errno != EWOULDBLOCK) closeSocket();
    return false;
  }
  bool receive(IpcStatus &status, int timeout_ms = 0)
  {
    if (fd_ < 0) return false;
    pollfd item{fd_, POLLIN, 0};
    if (::poll(&item, 1, timeout_ms) <= 0) return false;
    const auto size = ::recv(fd_, &status, sizeof(status), MSG_DONTWAIT | MSG_TRUNC);
    return size == static_cast<ssize_t>(sizeof(status)) && validIpcStatus(status);
  }
private:
  bool ensureConnected()
  {
    if (fd_ >= 0) return true;
    fd_ = ::socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd_ < 0) return false;
    sockaddr_un local{}; local.sun_family = AF_UNIX;
    std::memcpy(local.sun_path, local_.c_str(), local_.size() + 1);
    if (::bind(fd_, reinterpret_cast<sockaddr *>(&local), sizeof(local))) {closeSocket(); return false;}
    ::chmod(local_.c_str(), S_IRUSR | S_IWUSR);
    sockaddr_un remote{}; remote.sun_family = AF_UNIX;
    std::memcpy(remote.sun_path, path_.c_str(), path_.size() + 1);
    if (::connect(fd_, reinterpret_cast<sockaddr *>(&remote), sizeof(remote))) {closeSocket(); return false;}
    return true;
  }
  void closeSocket()
  {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1; ::unlink(local_.c_str());
  }
  std::string path_, local_;
  std::uint64_t local_nonce_, sequence_{0};
  int fd_{-1};
};

class NavigationBridgeRos final : public rclcpp::Node
{
public:
  NavigationBridgeRos()
  : Node("navigation_bridge_ros")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/g1/cmd_vel_ori");
    const auto socket_path = declare_parameter<std::string>(
      "ipc.socket_path", "/tmp/g1_navigation_bridge.sock");
    (void)declare_parameter<double>("input_timeout_s", 0.2);
    fusion_mode_ = declare_parameter<bool>("fusion_mode", false);
    input_header_max_age_s_ = declare_parameter<double>("input_header_max_age_s", 0.25);
    header_future_tolerance_s_ = declare_parameter<double>("header_future_tolerance_s", 0.05);
    status_fresh_s_ = declare_parameter<double>("manual_step.status_fresh_s", 0.5);
    config_.deadband = declare_parameter<double>("encoder.deadband", 0.15);
    config_.forward_speed_mps = declare_parameter<double>("encoder.forward_speed_mps", 0.8);
    config_.backward_speed_mps = declare_parameter<double>("encoder.backward_speed_mps", 0.8);
    config_.lateral_speed_mps = declare_parameter<double>("encoder.lateral_speed_mps", 0.8);
    config_.yaw_speed_rad_s = declare_parameter<double>("encoder.yaw_speed_rad_s", 0.8);
    if (!validConfig(config_) || !finite(input_header_max_age_s_) || input_header_max_age_s_ < 0.0 ||
        !finite(header_future_tolerance_s_) || header_future_tolerance_s_ < 0.0) {
      throw std::invalid_argument("Invalid navigation_bridge timing or encoder parameter");
    }

    sender_ = std::make_unique<UnixDatagramSender>(socket_path);
    const auto input_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    subscription_ = create_subscription<plan_interfaces::msg::CmdVelOri>(
      input_topic, input_qos,
      std::bind(&NavigationBridgeRos::onCommand, this, std::placeholders::_1));
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/g1/navigation_bridge/status", rclcpp::QoS(1));
    bridge_state_ = create_publisher<std_msgs::msg::String>(
      "/g1/navigation/bridge_state", rclcpp::QoS(1).reliable().transient_local());
    if (fusion_mode_) {
      control_ = create_subscription<plan_interfaces::msg::NavigationControl>(
        "/g1/navigation/control", rclcpp::QoS(1).reliable().transient_local(),
        [this](const plan_interfaces::msg::NavigationControl::SharedPtr value) {
          // This is an explicit pause/enable state, without a heartbeat lease.
          // Missing control messages and diagnostic SDK state do not deny output.
          control_enabled_ = value->enabled;
          IpcCommand control;
          control.kind = control_enabled_ ? IpcKind::Enable : IpcKind::Pause;
          sender_->send(control);
          if (!control_enabled_ || !value->discard_previous_path) clear_applied_ = false;
          if (control_enabled_ && value->discard_previous_path &&
              (!clear_applied_ || value->replacement_goal_id != last_clear_goal_id_)) {
            // Only the explicit replacement command is deduplicated. Session,
            // epoch and generation do not control clearing or velocity output.
            IpcCommand clear; clear.kind = IpcKind::Clear;
            if (sender_->send(clear)) {
              clear_applied_ = true; last_clear_goal_id_ = value->replacement_goal_id;
            }
          }
        });
    }
    resume_ = create_service<std_srvs::srv::Trigger>("/g1/navigation/bridge_resume",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> reply) {
        pollStatus();
        IpcCommand request; request.kind = IpcKind::Resume;
        if (!sender_->send(request)) {reply->message = "SDK socket unavailable"; return;}
        const auto deadline = steadyNs() + 300000000;
        while (steadyNs() < deadline) {
          IpcStatus state;
          if (sender_->receive(state, 20)) {
            acceptStatus(state);
            if (state.reply_sequence == request.sequence) {
              reply->success = (state.flags & OperationAccepted) && (state.flags & Ready);
              if (reply->success) control_enabled_ = true;
              reply->message = reply->success ? "resumed; control_epoch=" + std::to_string(state.control_epoch) :
                ((state.flags & Holding) ? "resume requires the selected controller to be in a walking state" :
                "resume requires no active handheld input");
              publishBridgeState(); return;
            }
          }
        }
        reply->message = "resume outcome unknown; query bridge_state before retrying";
      });
    // Direct moves live here, outside the lidar group: they keep working while
    // localization, planning and the waypoint queue restart.
    manual_service_ = create_service<plan_interfaces::srv::ManualStep>("/g1/control/manual_step",
      [this](const std::shared_ptr<plan_interfaces::srv::ManualStep::Request> request,
             std::shared_ptr<plan_interfaces::srv::ManualStep::Response> reply) {
        pollStatus();
        Json::Value body(Json::objectValue);
        body["owner_id"] = request->owner_id; body["request_id"] = request->request_id;
        body["reason"] = request->reason; body["segments"] = Json::Value(Json::arrayValue);
        for (const auto &segment : request->segments) {
          Json::Value item(Json::objectValue);
          item["lx"] = segment.lx; item["ly"] = segment.ly; item["rx"] = segment.rx;
          item["duration_s"] = segment.duration_s; body["segments"].append(item);
        }
        const bool was_active = manual_.active();
        auto result = manual_.submit(body, outlet(), steadyNs(), wallNs());
        if (!was_active && manual_.active()) manualTick();  // first packet without waiting for the timer
        reply->accepted = result["accepted"].asBool();
        reply->result_json = manual::compactJson(result);
        publishBridgeState();
      });
    manual_query_ = create_service<plan_interfaces::srv::QueryNavigationGoal>("/g1/control/query",
      [this](const std::shared_ptr<plan_interfaces::srv::QueryNavigationGoal::Request> request,
             std::shared_ptr<plan_interfaces::srv::QueryNavigationGoal::Response> reply) {
        reply->result_json = manual::compactJson(manual_.query(request->goal_id));
      });
    manual_cancel_ = create_service<plan_interfaces::srv::CancelNavigationGoal>("/g1/control/cancel",
      [this](const std::shared_ptr<plan_interfaces::srv::CancelNavigationGoal::Request> request,
             std::shared_ptr<plan_interfaces::srv::CancelNavigationGoal::Response> reply) {
        const bool was_active = manual_.active();
        auto result = manual_.cancel(request->owner_id, request->goal_id, request->reason, wallNs());
        if (was_active && !manual_.active()) sendNeutral();
        reply->cancelled = result["cancelled"].asBool();
        reply->result_json = manual::compactJson(result);
        publishBridgeState();
      });
    // Operator pause that works with or without the lidar group: the SDK gate
    // holds zero output until bridge_resume.
    pause_ = create_service<std_srvs::srv::Trigger>("/g1/control/pause",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> reply) {
        control_enabled_ = false;
        IpcCommand pause; pause.kind = IpcKind::Pause;
        reply->success = sender_->send(pause);
        manualTick();
        manual_.noteBarrier(wallNs());
        reply->message = reply->success ? "paused; resume with /g1/navigation/resume or /g1/navigation/bridge_resume" :
          "SDK socket unavailable; output is not confirmed paused";
        publishBridgeState();
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {
      pollStatus();
      manualTick();
      publishBridgeState();
    });
    RCLCPP_INFO(
      get_logger(), "ROS %s -> Unix socket %s, velocity frame g1_base_link",
      input_topic.c_str(), socket_path.c_str());
  }

private:
  static int64_t stampNanoseconds(const builtin_interfaces::msg::Time &stamp)
  {
    return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
  }

  bool headerIsUsable(const plan_interfaces::msg::CmdVelOri &message, const rclcpp::Time &now)
  {
    const int64_t stamp_ns = stampNanoseconds(message.header.stamp);
    if (stamp_ns == 0) {
      return true;
    }
    if (last_stamp_ns_ != 0 && stamp_ns <= last_stamp_ns_) {
      ++rejected_out_of_order_;
      return false;
    }
    const double age = (now.nanoseconds() - stamp_ns) * 1e-9;
    if (age > input_header_max_age_s_ || age < -header_future_tolerance_s_) {
      ++rejected_stale_;
      return false;
    }
    return true;
  }

  void onCommand(const plan_interfaces::msg::CmdVelOri::SharedPtr message)
  {
    const auto now = get_clock()->now();
    if (!headerIsUsable(*message, now)) {
      publishDiagnostics("rejected input command");
      return;
    }
    if (!control_enabled_) return;  // Explicit pause/stop only; initially enabled.
    if (manual_.active()) {++preempted_; return;}  // A manual step owns the outlet until it ends.
    const auto converted = convert(*message, config_);
    if (!converted) {
      ++rejected_invalid_;
      publishDiagnostics("rejected non-finite or invalid input command");
      return;
    }
    IpcCommand packet;
    packet.lx = converted->lx;
    packet.ly = converted->ly;
    packet.rx = converted->rx;
    packet.ry = converted->ry;
    packet.keys = converted->keys;
    if (!sender_->send(packet)) {
      ++send_failures_;
      publishDiagnostics("SDK2 bridge socket unavailable or packet dropped");
      return;
    }
    if (message->header.stamp.sec != 0 || message->header.stamp.nanosec != 0) {
      last_stamp_ns_ = stampNanoseconds(message->header.stamp);
    }
    ++accepted_;
  }

  // ---- direct moves: the control group's open-loop joystick sequences ----
  manual::Outlet outlet() const
  {
    manual::Outlet value;
    value.seen = status_received_ns_ != 0;
    value.fresh = value.seen && steadyNs() - status_received_ns_ <= static_cast<std::int64_t>(status_fresh_s_ * 1e9);
    value.ready = value.seen && (status_.flags & Ready);
    value.takeover = value.seen && (status_.flags & (ManualLatched | RemoteActive));
    value.paused = !control_enabled_ || (value.seen && (status_.flags & Paused));
    value.holding = value.seen && (status_.flags & (Holding | ArmVelocityInhibited));
    return value;
  }
  void manualTick()
  {
    const auto state = outlet();
    // A takeover or pause seen here also fences a queue restore across a lidar restart.
    const bool held = state.takeover || state.paused || state.holding;
    if (held && !held_) manual_.noteBarrier(wallNs());
    held_ = held;
    std::string ended;
    const auto axes = manual_.tick(state, steadyNs(), wallNs(), &ended);
    if (axes) {
      IpcCommand packet;
      packet.lx = axes->lx; packet.ly = axes->ly; packet.rx = axes->rx; packet.ry = 0.0F; packet.keys = 0;
      if (!sender_->send(packet)) {++send_failures_; publishDiagnostics("SDK2 bridge socket unavailable during manual step");}
    } else if (!ended.empty()) {
      sendNeutral();
    }
  }
  void sendNeutral()
  {
    // An explicit neutral packet: the outlet must not wait for its 0.2 s watchdog.
    IpcCommand zero; sender_->send(zero);
  }
  static std::string jsonEscape(const std::string &text)
  {
    std::string out;
    for (const char c : text) {
      if (c == '"' || c == '\\') {out.push_back('\\'); out.push_back(c);}
      else if (static_cast<unsigned char>(c) < 0x20) out.push_back(' ');
      else out.push_back(c);
    }
    return out;
  }
  std::string manualStepJson() const
  {
    const auto report = manual_.report();
    return report.isNull() ? "null" : manual::compactJson(report);
  }

  void acceptStatus(const IpcStatus &value)
  {
    status_this_poll_ = true;
    status_ = value; status_received_ns_ = steadyNs();
  }
  void pollStatus()
  {
    status_this_poll_ = false;
    IpcStatus state;
    while (sender_->receive(state)) acceptStatus(state);
    IpcCommand query; query.kind = IpcKind::Status; sender_->send(query);
  }
  void publishBridgeState()
  {
    std_msgs::msg::String output;
    const bool seen = status_received_ns_ != 0;
    const double age = seen ? std::max(0.0, (steadyNs() - status_received_ns_) * 1e-9) : -1.0;
    constexpr auto arm_permission = ArmRegularReserved | ArmVelocityInhibited;
    const bool arm_available = seen && age <= 1.0 &&
      status_.sink == static_cast<std::uint8_t>(SinkKind::Loco) &&
      status_.controller_state == static_cast<std::uint8_t>(ControllerState::Walking) &&
      isRegularArmOperatingMode(status_.fsm_id, status_.fsm_mode) &&
      (status_.flags & arm_permission) == arm_permission &&
      !(status_.flags & (Ready | Paused | ManualLatched | RemoteActive));
    std::ostringstream json;
    json << "{\"boot_id\":\"" << status_.boot_id << "\",\"control_epoch\":" << status_.control_epoch
         << ",\"manual_latched\":" << ((status_.flags & ManualLatched) ? "true" : "false")
         << ",\"remote_active\":" << ((status_.flags & RemoteActive) ? "true" : "false")
         << ",\"remote_fresh\":" << (seen && (status_.flags & RemoteFresh) ? "true" : "false")
         << ",\"ready\":" << (seen && (status_.flags & Ready) ? "true" : "false")
         << ",\"sdk_status_fresh\":" << (status_this_poll_ ? "true" : "false")
         << ",\"sdk_status_seen\":" << (seen ? "true" : "false")
         << ",\"ready_is_diagnostic\":true"
         << ",\"sdk_status_age_s\":" << age
         // A controller hold stops the route exactly like a pause: queues clear and wait for resume.
         << ",\"sdk_paused\":" << ((status_.flags & (Paused | Holding | ArmVelocityInhibited)) ? "true" : "false")
         << ",\"sdk_explicitly_paused\":" << ((status_.flags & Paused) ? "true" : "false")
         << ",\"controller_holding\":" << ((status_.flags & Holding) ? "true" : "false")
         << ",\"arm_velocity_inhibited\":" << ((status_.flags & ArmVelocityInhibited) ? "true" : "false")
         << ",\"arm_regular_reserved\":" << ((status_.flags & ArmRegularReserved) ? "true" : "false")
         << ",\"arm_mode_phase\":" << (status_.reserved2 & 0xff)
         << ",\"arm_mode_error\":" << (status_.reserved2 >> 8)
         << ",\"sink\":\"" << sinkName(seen ? status_.sink : 0) << "\""
         << ",\"controller_state\":\"" << controllerStateName(seen ? status_.controller_state : 0) << "\""
         << ",\"outlet_arm_sdk_available\":" << (arm_available ? "true" : "false")
         << ",\"fsm_id\":" << status_.fsm_id << ",\"fsm_mode\":" << status_.fsm_mode
         << ",\"control_enabled\":" << (control_enabled_ ? "true" : "false")
         << ",\"fusion_mode\":" << (fusion_mode_ ? "true" : "false")
         << ",\"sdk_monotonic_ns\":" << status_.monotonic_ns
         << ",\"manual_step\":" << manualStepJson()
         << ",\"queue_barrier_wall_ns\":" << manual_.barrierWallNs()
         << ",\"preempted_commands\":" << preempted_
         << ",\"reason\":\"" << (!seen ? "sdk_status_unseen" : gateReasonName(status_.reason)) << "\"}";
    output.data = json.str(); bridge_state_->publish(output);
  }

  void publishDiagnostics(const std::string &message)
  {
    if (!diagnostics_->get_subscription_count()) {
      return;
    }
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = get_clock()->now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "navigation_bridge_ros";
    status.hardware_id = "g1_mpc_to_local_sdk2_socket";
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = message;
    status.values.push_back(keyValue("accepted", accepted_));
    status.values.push_back(keyValue("rejected_invalid", rejected_invalid_));
    status.values.push_back(keyValue("rejected_stale", rejected_stale_));
    status.values.push_back(keyValue("rejected_out_of_order", rejected_out_of_order_));
    status.values.push_back(keyValue("send_failures", send_failures_));
    array.status.push_back(std::move(status));
    diagnostics_->publish(array);
  }

  static diagnostic_msgs::msg::KeyValue keyValue(const std::string &key, uint64_t value)
  {
    diagnostic_msgs::msg::KeyValue item;
    item.key = key;
    item.value = std::to_string(value);
    return item;
  }

  EncoderConfig config_;
  double input_header_max_age_s_{0.25};
  double header_future_tolerance_s_{0.05};
  int64_t last_stamp_ns_{0};
  bool fusion_mode_{false}, control_enabled_{true};
  bool clear_applied_{false};
  std::string last_clear_goal_id_;
  manual::ManualStepCore manual_{wallNs()};
  double status_fresh_s_{0.5};
  bool held_{false};
  uint64_t preempted_{0};
  rclcpp::Service<plan_interfaces::srv::ManualStep>::SharedPtr manual_service_;
  rclcpp::Service<plan_interfaces::srv::QueryNavigationGoal>::SharedPtr manual_query_;
  rclcpp::Service<plan_interfaces::srv::CancelNavigationGoal>::SharedPtr manual_cancel_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_;
  IpcStatus status_;
  bool status_this_poll_{false};
  std::int64_t status_received_ns_{0};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr bridge_state_;
  rclcpp::Subscription<plan_interfaces::msg::NavigationControl>::SharedPtr control_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_;
  rclcpp::TimerBase::SharedPtr timer_;
  uint64_t accepted_{0};
  uint64_t rejected_invalid_{0};
  uint64_t rejected_stale_{0};
  uint64_t rejected_out_of_order_{0};
  uint64_t send_failures_{0};
  std::unique_ptr<UnixDatagramSender> sender_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<plan_interfaces::msg::CmdVelOri>::SharedPtr subscription_;
};

}  // namespace navigation_bridge

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<navigation_bridge::NavigationBridgeRos>());
    rclcpp::shutdown();
  } catch (const std::exception &error) {
    rclcpp::shutdown();
    std::fprintf(stderr, "navigation_bridge_ros: %s\n", error.what());
    return 1;
  }
  return 0;
}
