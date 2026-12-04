#include "mpc_tracking/forward_tracker.hpp"
#include "mpc_tracking/planar_velocity.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <plan_interfaces/msg/cmd_vel_ori.hpp>
#include <plan_interfaces/msg/minco_trajectory.hpp>
#include <plan_interfaces/navigation_identity.hpp>
#include <plan_interfaces/srv/cancel_light_nav_tracking.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <Eigen/Geometry>
#include <array>
#include <chrono>
#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <unordered_map>
#include <utility>

namespace {
double steadyNow() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool decode(const geometry_msgs::msg::Pose &input, g1_se2::Pose &output) {
  const auto &v=input.orientation;
  Eigen::Quaterniond q(v.w,v.x,v.y,v.z);
  const double magnitude=q.norm();
  if(!q.coeffs().allFinite() || !std::isfinite(magnitude) || magnitude<1e-6 ||
     !std::isfinite(input.position.z)) return false;
  q.normalize();
  output={input.position.x,input.position.y,
    std::atan2(2*(q.w()*q.z()+q.x()*q.y()),1-2*(q.y()*q.y()+q.z()*q.z()))};
  return g1_se2::finite(output);
}
}  // namespace

class ForwardPathNode : public rclcpp::Node {
public:
  explicit ForwardPathNode(const rclcpp::NodeOptions &options=rclcpp::NodeOptions())
  : Node("forward_path_tracking",options),tracker_(loadTrackerConfig()) {
    odom_timeout_=declare_parameter("controller.odom_timeout_s",0.5);
    world_=declare_parameter("frames.world",std::string("map"));
    body_=declare_parameter("frames.body",std::string("g1_base_link"));
    if(!std::isfinite(odom_timeout_) || odom_timeout_<=0 || world_.empty() || body_.empty())
      throw std::invalid_argument("invalid LightNav tracker parameters");

    cmd_pub_=create_publisher<plan_interfaces::msg::CmdVelOri>("/g1/cmd_vel_ori",10);
    status_pub_=create_publisher<std_msgs::msg::String>("/g1/controller/status",10);
    const auto display_qos=rclcpp::QoS(1).reliable().transient_local();
    path_pub_=create_publisher<nav_msgs::msg::Path>("/g1/controller/reference_path",display_qos);
    received_pub_=create_publisher<visualization_msgs::msg::Marker>(
      "/g1/controller/received_trajectory",display_qos);
    planned_pub_=create_publisher<visualization_msgs::msg::Marker>(
      "/g1/controller/planned_trajectory",display_qos);
    goal_sub_=create_subscription<geometry_msgs::msg::PoseStamped>("/g1/goal_pose",10,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){onGoal(*m);});
    traj_sub_=create_subscription<plan_interfaces::msg::MincoTrajectory>("/minco_trajectory",10,
      [this](plan_interfaces::msg::MincoTrajectory::ConstSharedPtr m){onTrajectory(*m);});
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/Odometry_to_base_link",rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m){onOdom(*m);});
    lightnav_cancel_=create_service<plan_interfaces::srv::CancelLightNavTracking>("/g1/navigation/lightnav_cancel",
      [this](const std::shared_ptr<plan_interfaces::srv::CancelLightNavTracking::Request> request,
             std::shared_ptr<plan_interfaces::srv::CancelLightNavTracking::Response> response) {
        cancelLightNav(*request,*response);
      });
    timer_=create_wall_timer(std::chrono::milliseconds(10),[this]{tick();});
  }

private:
  friend struct ForwardNodeTestPeer;

  g1_forward::Config loadTrackerConfig() {
    g1_forward::Config c;
    c.yaw_max=declare_parameter("forward.max_yaw_command_rad_s",c.yaw_max);
    c.yaw_rate_limit=declare_parameter("forward.max_yaw_command_rate_rad_s2",c.yaw_rate_limit);
    c.stop_radius=declare_parameter("controller.stop_threshold",c.stop_radius);
    c.yaw_tolerance=declare_parameter("controller.final_yaw_tolerance_deg",15.0)*g1_se2::pi/180.0;
    c.heading_kp=declare_parameter("forward.heading_kp",c.heading_kp);
    c.rotation_exit_rate=declare_parameter("forward.rotation_exit_rate_rad_s",c.rotation_exit_rate);
    c.yaw_damping=declare_parameter("forward.yaw_damping",c.yaw_damping);
    c.waypoint_speed_max=declare_parameter("forward.lightnav_max_speed_m_s",c.waypoint_speed_max);
    c.waypoint_acceleration=declare_parameter("forward.lightnav_acceleration_m_s2",c.waypoint_acceleration);
    return c;
  }

  bool fresh(const rclcpp::Time &stamp,double limit) const {
    const double age=(now()-stamp).seconds();
    return stamp.nanoseconds()>0 && age>=-0.05 && age<=limit;
  }

  bool odometryFresh(double steady_time) const {
    return odom_valid_ && steady_time-odom_received_<=odom_timeout_ &&
      fresh(rclcpp::Time(odom_stamp_,RCL_ROS_TIME),odom_timeout_);
  }

  void rejectTrajectory(const std::string &reason) {
    RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Rejected LightNav replacement: %s",reason.c_str());
    if(!tracker_.hasPath()) stop(reason);
  }

  bool stageLightNav(const std_msgs::msg::Header &header) {
    if(header.frame_id!=world_ || header.stamp.sec<0 || header.stamp.nanosec>=1000000000U) return false;
    const auto stamp=rclcpp::Time(header.stamp).nanoseconds();
    const auto now_ns=now().nanoseconds();
    if(stamp<=0 || stamp<=trajectory_stamp_ ||
       stamp-lightnav_future_tolerance_ns_>now_ns || stamp<lightnav_pending_.stamp) return false;
    if(stamp>lightnav_pending_.stamp) {
      lightnav_pending_={};
      lightnav_pending_.stamp=stamp;
    }
    return true;
  }

  void onGoal(const geometry_msgs::msg::PoseStamped &msg) {
    g1_se2::Pose goal;
    if(!decode(msg.pose,goal) || !stageLightNav(msg.header)) return;
    lightnav_pending_.goal=goal;
    commitLightNavPair();
  }

  void onTrajectory(const plan_interfaces::msg::MincoTrajectory &msg) {
    const auto fence=lightnav_cancelled_.find(msg.navigation_session);
    if(msg.navigation_session.empty() || msg.navigation_session.size()>128 || msg.goal_id.empty() ||
       msg.navigation_generation==0 ||
       (fence!=lightnav_cancelled_.end() && msg.navigation_generation<=fence->second) ||
       (msg.navigation_session==navigation_session_ && msg.navigation_generation<=navigation_generation_) ||
       !msg.has_terminal_yaw || msg.piece_n<=0 || msg.piece_n>1000 ||
       msg.points.size()!=static_cast<size_t>(msg.piece_n-1) ||
       msg.times.size()!=static_cast<size_t>(msg.piece_n) ||
       msg.waypoint_yaws.size()!=static_cast<size_t>(msg.piece_n)+1 ||
       !std::isfinite(msg.terminal_yaw)) {
      rejectTrajectory("invalid_lightnav_trajectory");
      return;
    }
    std::vector<g1_forward::Point> path;
    path.reserve(msg.waypoint_yaws.size());
    const auto push=[&path](double x,double y,double yaw,double time) {
      if(!g1_se2::finite(g1_se2::Pose{x,y,yaw}) || !std::isfinite(time)) return false;
      path.push_back({x,y,0.0,g1_se2::wrap(yaw),time});
      return true;
    };
    if(!push(msg.head_position[0],msg.head_position[1],msg.waypoint_yaws.front(),0.0)) return;
    double time=0.0;
    for(size_t i=0;i<msg.times.size();++i) {
      if(!std::isfinite(msg.times[i]) || msg.times[i]<=0.0 || time+msg.times[i]<=time) return;
      time+=msg.times[i];
      const bool last=i+1==msg.times.size();
      const double x=last?msg.tail_position[0]:msg.points[i].x;
      const double y=last?msg.tail_position[1]:msg.points[i].y;
      if(!push(x,y,msg.waypoint_yaws[i+1],time)) return;
    }
    const g1_se2::Pose endpoint{path.back().x,path.back().y,path.back().heading};
    if(std::abs(g1_se2::wrap(endpoint.yaw-g1_se2::wrap(msg.terminal_yaw)))>1e-3 || !stageLightNav(msg.header)) return;
    lightnav_pending_.trajectory=LightNavTrajectory{
      msg.navigation_session,msg.goal_id,msg.navigation_generation,msg.control_epoch,endpoint,std::move(path)};
    commitLightNavPair();
  }

  void commitLightNavPair() {
    if(!lightnav_pending_.goal || !lightnav_pending_.trajectory) return;
    const auto &goal=*lightnav_pending_.goal;
    auto &trajectory=*lightnav_pending_.trajectory;
    if(g1_se2::distance(trajectory.endpoint,goal)>1e-3 ||
       std::abs(g1_se2::wrap(trajectory.endpoint.yaw-goal.yaw))>1e-3) {
      rejectTrajectory("lightnav_goal_trajectory_mismatch");
      return;
    }
    // Keep the identity gate and executable path atomic even on geometry rejection.
    const rclcpp::Time stamp(lightnav_pending_.stamp,RCL_ROS_TIME);
    const auto header_stamp=static_cast<builtin_interfaces::msg::Time>(stamp);
    auto gate=lightnav_identity_gate_;
    if(!gate.accept(trajectory.session,trajectory.generation,header_stamp.sec,header_stamp.nanosec,
                    now().nanoseconds()) ||
       !tracker_.setPath(std::move(trajectory.points))) {
      lightnav_pending_.trajectory.reset();
      rejectTrajectory("invalid_lightnav_pair");
      return;
    }
    lightnav_identity_gate_=std::move(gate);
    navigation_session_=std::move(trajectory.session);
    navigation_goal_id_=std::move(trajectory.goal_id);
    navigation_generation_=trajectory.generation;
    navigation_epoch_=trajectory.control_epoch;
    trajectory_stamp_=lightnav_pending_.stamp;
    path_goal_=trajectory.endpoint;
    last_status_=0.0;
    lightnav_pending_={};
    publishPath();
  }

  void cancelLightNav(const plan_interfaces::srv::CancelLightNavTracking::Request &request,
                      plan_interfaces::srv::CancelLightNavTracking::Response &response) {
    if(request.session_id.empty() || request.session_id.size()>128) {
      response.reason="invalid_session";
      return;
    }
    auto &fence=lightnav_cancelled_[request.session_id];
    fence=std::max(fence,request.through_generation);
    const auto &pending=lightnav_pending_.trajectory;
    const bool other_pending=pending && pending->session!=request.session_id;
    if(pending && !other_pending && pending->generation<=fence) lightnav_pending_={};
    if(tracker_.hasPath() && navigation_session_!=request.session_id) {
      response.reason="different_session_active";
      return;
    }
    if(tracker_.hasPath() && navigation_generation_>fence) {
      response.stopped=!other_pending;
      response.reason=other_pending?"different_session_pending":"older_generations_cancelled";
      return;
    }
    if(tracker_.hasPath()) {
      tracker_.clear();
      clearPathDisplay();
      stop("lightnav_cancelled");
    } else if(!other_pending) {
      stop("lightnav_cancelled");
    }
    response.stopped=!other_pending;
    response.reason=other_pending?"different_session_pending":"lightnav_cancelled";
  }

  void onOdom(const nav_msgs::msg::Odometry &msg){
    if(msg.header.stamp.sec<0 || msg.header.stamp.nanosec>=1000000000U) {
      odom_valid_=false;
      stop("invalid_odometry");
      return;
    }
    g1_se2::Pose p;const rclcpp::Time stamp(msg.header.stamp);
    if(msg.header.frame_id!=world_||msg.child_frame_id!=body_||!fresh(stamp,odom_timeout_)||
       stamp.nanoseconds()<=odom_stamp_||!decode(msg.pose.pose,p)){odom_valid_=false;stop("invalid_odometry");return;}
    try{
      const auto &q=msg.pose.pose.orientation;
      const auto &v=msg.twist.twist.linear;
      const auto &w=msg.twist.twist.angular;
      const auto world=g1_navigation::planarVelocityInWorld({q.w,q.x,q.y,q.z},{v.x,v.y,v.z},{w.x,w.y,w.z});
      const double c=std::cos(p.yaw),s=std::sin(p.yaw);
      velocity_={c*world.x()+s*world.y(),-s*world.x()+c*world.y(),world.z()};
      odom_pose_=p;odom_stamp_=stamp.nanoseconds();odom_received_=steadyNow();odom_valid_=true;
    }catch(const std::exception&){odom_valid_=false;stop("invalid_odometry_twist");}
  }
  void tick() {
    const double begin=steadyNow();
    const auto stamp=now();
    const double dt=last_tick_>0?std::clamp(begin-last_tick_,0.001,0.05):0.01;
    last_tick_=begin;
    if(last_clock_ && stamp.nanoseconds()<last_clock_) {
      tracker_.clear();
      clearPathDisplay();
      odom_valid_=false;
      odom_stamp_=0;
      lightnav_pending_={};
      last_clock_=stamp.nanoseconds();
      stop("clock_reversed");
      return;
    }
    last_clock_=stamp.nanoseconds();
    if(!odometryFresh(begin)) {
      stop("stale_odometry");
      return;
    }
    if(!tracker_.hasPath()) {
      stop("waiting_for_trajectory");
      return;
    }
    const double age=std::max(0.0,(stamp-rclcpp::Time(odom_stamp_,RCL_ROS_TIME)).seconds());
    const auto current=g1_se2::advance(odom_pose_,velocity_[0],velocity_[1],velocity_[2],age);
    const auto result=tracker_.step(current,dt,velocity_[2]);
    publish(result,1000.0*(steadyNow()-begin));
  }

  void stop(const std::string &reason) {
    tracker_.stop();
    g1_forward::Output result;
    result.reason=reason;
    publish(result,0.0);
  }

  void publish(const g1_forward::Output &result,double elapsed_ms) {
    const auto stamp=now();
    const auto instant=steadyNow();
    plan_interfaces::msg::CmdVelOri command;
    command.header.stamp=stamp;
    command.header.frame_id=body_;
    command.v_x=result.vx;
    command.v_y=result.vy;
    command.v_yaw=result.yaw;
    command.ori_yaw=result.heading_error;
    command.map_session_id=navigation_session_;
    command.goal_id=navigation_goal_id_;
    command.generation=navigation_generation_;
    command.control_epoch=navigation_epoch_;
    command.fusion_valid=odometryFresh(instant);
    cmd_pub_->publish(command);

    if(result.reason==last_reason_ && instant-last_status_<0.1) return;
    last_reason_=result.reason;
    last_status_=instant;
    const char *has_path=tracker_.hasPath()?"true":"false";
    std::ostringstream ss;
    ss<<"{\"session_id\":"<<std::quoted(navigation_session_)
      <<",\"generation\":"<<navigation_generation_
      <<",\"has_goal\":"<<has_path
      <<",\"has_path\":"<<has_path
      <<",\"mode\":"<<std::quoted(result.mode)
      <<",\"reason\":"<<std::quoted(result.reason)
      <<",\"progress_m\":"<<result.progress
      <<",\"reference_yaw\":"<<result.reference_yaw
      <<",\"deviation_m\":"<<result.deviation
      <<",\"heading_error_rad\":"<<result.heading_error
      <<",\"command_vx_m_s\":"<<result.vx
      <<",\"command_vy_m_s\":"<<result.vy
      <<",\"command_yaw_rad_s\":"<<result.yaw
      <<",\"speed_limit_m_s\":"<<result.speed_limit
      <<",\"compute_ms\":"<<elapsed_ms<<"}";
    std_msgs::msg::String status;
    status.data=ss.str();
    status_pub_->publish(status);
    RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,
      "lightnav_control mode=%s reason=%s pose=(%.3f,%.3f,%.3f) goal=(%.3f,%.3f) "
      "vx=%.3f vy=%.3f yaw_cmd=%.3f",
      result.mode.c_str(),result.reason.c_str(),odom_pose_.x,odom_pose_.y,odom_pose_.yaw,
      path_goal_.x,path_goal_.y,result.vx,result.vy,result.yaw);
  }

  void publishPath(){
    nav_msgs::msg::Path path;path.header.stamp=now();path.header.frame_id=world_;
    visualization_msgs::msg::Marker marker;marker.header=path.header;marker.ns="received_trajectory";
    marker.id=0;marker.type=visualization_msgs::msg::Marker::LINE_STRIP;marker.action=visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w=1;marker.scale.x=0.04;marker.color.r=0.1;marker.color.g=0.8;marker.color.b=0.8;marker.color.a=1;
    for(const auto &p:tracker_.path()){
      geometry_msgs::msg::PoseStamped pose;pose.header=path.header;pose.pose.position.x=p.x;pose.pose.position.y=p.y;
      pose.pose.orientation.z=std::sin(p.heading/2);pose.pose.orientation.w=std::cos(p.heading/2);path.poses.push_back(pose);
      geometry_msgs::msg::Point point;point.x=p.x;point.y=p.y;marker.points.push_back(point);
    }
    path_pub_->publish(path);received_pub_->publish(marker);marker.ns="planned_trajectory";planned_pub_->publish(marker);
  }
  void clearPathDisplay(){
    nav_msgs::msg::Path path;path.header.stamp=now();path.header.frame_id=world_;path_pub_->publish(path);
    visualization_msgs::msg::Marker marker;marker.header=path.header;marker.id=0;
    marker.action=visualization_msgs::msg::Marker::DELETE;
    marker.ns="received_trajectory";received_pub_->publish(marker);
    marker.ns="planned_trajectory";planned_pub_->publish(marker);
  }
  struct LightNavTrajectory {
    std::string session,goal_id;
    std::uint64_t generation,control_epoch;
    g1_se2::Pose endpoint;
    std::vector<g1_forward::Point> points;
  };
  struct LightNavPending {
    std::int64_t stamp{};
    std::optional<g1_se2::Pose> goal;
    std::optional<LightNavTrajectory> trajectory;
  };
  static constexpr std::int64_t lightnav_future_tolerance_ns_=50000000LL;
  LightNavPending lightnav_pending_;
  std::unordered_map<std::string,std::uint64_t> lightnav_cancelled_;
  plan_interfaces::NavigationIdentityGate lightnav_identity_gate_;
  g1_forward::Tracker tracker_;
  g1_se2::Pose odom_pose_,path_goal_;
  std::array<double,3> velocity_{};
  std::string world_,body_,last_reason_,navigation_session_,navigation_goal_id_;
  double odom_timeout_{0},odom_received_{0},last_tick_{0},last_status_{0};
  std::int64_t odom_stamp_{0},last_clock_{0},trajectory_stamp_{0};
  std::uint64_t navigation_generation_{0},navigation_epoch_{0};
  bool odom_valid_{false};
  rclcpp::Service<plan_interfaces::srv::CancelLightNavTracking>::SharedPtr lightnav_cancel_;
  rclcpp::Publisher<plan_interfaces::msg::CmdVelOri>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr received_pub_,planned_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<plan_interfaces::msg::MincoTrajectory>::SharedPtr traj_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#ifndef G1_FORWARD_NODE_TEST
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try {
    rclcpp::spin(std::make_shared<ForwardPathNode>());
  } catch(const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("forward_path_tracking"),"%s",e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
#endif
