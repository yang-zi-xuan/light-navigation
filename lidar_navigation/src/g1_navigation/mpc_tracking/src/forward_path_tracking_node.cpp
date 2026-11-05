#include "mpc_tracking/forward_tracker.hpp"
#include "mpc_tracking/planar_velocity.hpp"
#include "gcopter/minco.hpp"
#include "gcopter/traj_representation.hpp"
#include "gcopter/navigation_identity.hpp"
#include <plan_interfaces/msg/navigation_goal.hpp>
#include <plan_interfaces/msg/navigation_control.hpp>
#include <plan_interfaces/msg/navigation_event.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <plan_interfaces/msg/minco_trajectory.hpp>
#include <plan_interfaces/navigation_identity.hpp>
#include <plan_interfaces/msg/navigation_progress.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <plan_interfaces/msg/cmd_vel_ori.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <Eigen/Geometry>
#include <array>
#include <chrono>
#include <memory>
#include <sstream>

namespace {
double steadyNow(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
bool decode(const geometry_msgs::msg::Pose &input,g1_se2::Pose &out){
  const auto &v=input.orientation;Eigen::Quaterniond q(v.w,v.x,v.y,v.z);
  if(!q.coeffs().allFinite()||q.norm()<1e-6||!std::isfinite(input.position.z))return false;
  q.normalize();out={input.position.x,input.position.y,
    std::atan2(2*(q.w()*q.z()+q.x()*q.y()),1-2*(q.y()*q.y()+q.z()*q.z()))};
  return g1_se2::finite(out);
}
}
class ForwardPathNode:public rclcpp::Node {
public:
  explicit ForwardPathNode(const rclcpp::NodeOptions &options=rclcpp::NodeOptions()):Node("forward_path_tracking",options){
    fusion_mode_=declare_parameter("fusion_mode",false);
    g1_forward::Config c;
    c.speed_min=declare_parameter("forward.turn_speed_m_s",c.speed_min);
    c.speed_max=declare_parameter("forward.cruise_speed_m_s",c.speed_max);
    c.yaw_max=declare_parameter("forward.max_yaw_command_rad_s",c.yaw_max);
    c.yaw_rate_limit=declare_parameter("forward.max_yaw_command_rate_rad_s2",c.yaw_rate_limit);
    c.stop_radius=declare_parameter("controller.stop_threshold",c.stop_radius);
    c.yaw_tolerance=declare_parameter("controller.final_yaw_tolerance_deg",15.0)*g1_se2::pi/180;
    c.final_kp=declare_parameter("controller.final_yaw_kp",c.final_kp);
    c.final_yaw_max=declare_parameter("controller.final_yaw_rate_max",c.final_yaw_max);
    c.lookahead_base=declare_parameter("forward.lookahead_base_m",c.lookahead_base);
    c.lookahead_speed=declare_parameter("forward.lookahead_speed_s",c.lookahead_speed);
    c.lookahead_curvature=declare_parameter("forward.lookahead_curvature_m2",c.lookahead_curvature);
    c.heading_kp=declare_parameter("forward.heading_kp",c.heading_kp);
    c.tracking_yaw_gain=declare_parameter("forward.tracking_yaw_gain",c.tracking_yaw_gain);
    c.full_speed_angle=declare_parameter("forward.full_speed_angle_deg",10.0)*g1_se2::pi/180;
    c.rotate_enter_angle=declare_parameter("forward.rotate_enter_angle_deg",50.0)*g1_se2::pi/180;
    c.rotate_exit_angle=declare_parameter("forward.rotate_exit_angle_deg",30.0)*g1_se2::pi/180;
    c.rotation_exit_rate=declare_parameter("forward.rotation_exit_rate_rad_s",c.rotation_exit_rate);
    c.min_rotation_command=declare_parameter("forward.min_rotation_command_rad_s",c.min_rotation_command);
    c.yaw_damping=declare_parameter("forward.yaw_damping",c.yaw_damping);
    c.deviation_limit=declare_parameter("replan.deviation_threshold",c.deviation_limit);
    c.projection_window=declare_parameter("forward.projection_window_m",c.projection_window);
    tracker_speed_=c.speed_max;
    tracker_=std::make_unique<g1_forward::Tracker>(c);
    odom_timeout_=declare_parameter("controller.odom_timeout_s",0.5);
    replan_cooldown_=declare_parameter("replan.cooldown",2.0);
    endpoint_tolerance_=declare_parameter("forward.endpoint_match_tolerance_m",0.52);
    sample_spacing_=declare_parameter("forward.sample_spacing_m",0.05);
    world_=declare_parameter("frames.world",std::string("map"));
    body_=declare_parameter("frames.body",std::string("g1_base_link"));
    if(odom_timeout_<=0||replan_cooldown_<=0||endpoint_tolerance_<0||
       sample_spacing_<=0||sample_spacing_>0.2||world_.empty()||body_.empty())
      throw std::invalid_argument("invalid forward node parameters");
    cmd_pub_=create_publisher<plan_interfaces::msg::CmdVelOri>("/g1/cmd_vel_ori",10);
    status_pub_=create_publisher<std_msgs::msg::String>("/g1/controller/status",10);
    active_path_pub_=create_publisher<nav_msgs::msg::Path>("/g1/navigation/active_path",rclcpp::QoS(1).reliable().transient_local());
    path_pub_=create_publisher<nav_msgs::msg::Path>("/g1/controller/reference_path",rclcpp::QoS(1).reliable().transient_local());
    received_pub_=create_publisher<visualization_msgs::msg::Marker>("/g1/controller/received_trajectory",rclcpp::QoS(1).reliable().transient_local());
    planned_pub_=create_publisher<visualization_msgs::msg::Marker>("/g1/controller/planned_trajectory",rclcpp::QoS(1).reliable().transient_local());
    replan_pub_=create_publisher<std_msgs::msg::Empty>("/force_replan",10);
    rcl_interfaces::msg::ParameterDescriptor queue_descriptor;
    queue_descriptor.description="Use generation-tagged commands from the sole waypoint queue; startup only.";
    queue_enabled_=declare_parameter("queue.enabled",false,queue_descriptor);
    progress_pub_=create_publisher<plan_interfaces::msg::NavigationProgress>("/g1/navigation/progress",10);
    if(fusion_mode_&&queue_enabled_)
      throw std::invalid_argument("fusion_mode and queue.enabled are mutually exclusive");
    if(queue_enabled_)
      queue_goal_sub_=create_subscription<plan_interfaces::msg::NavigationGoal>("/g1/navigation/active_goal",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](plan_interfaces::msg::NavigationGoal::ConstSharedPtr m){onQueueGoal(*m);});
    else if(!fusion_mode_)
      goal_sub_=create_subscription<geometry_msgs::msg::PoseStamped>("/g1/goal_pose",10,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){onGoal(*m);});
    if(fusion_mode_){
      event_pub_=create_publisher<plan_interfaces::msg::NavigationEvent>("/g1/navigation/events",20);
      fusion_goal_sub_=create_subscription<plan_interfaces::msg::NavigationGoal>("/g1/navigation/goal",rclcpp::QoS(1).reliable(),
        [this](plan_interfaces::msg::NavigationGoal::ConstSharedPtr m){onFusionGoal(*m);});
      control_sub_=create_subscription<plan_interfaces::msg::NavigationControl>("/g1/navigation/control",rclcpp::QoS(1).reliable().transient_local(),
        [this](plan_interfaces::msg::NavigationControl::ConstSharedPtr m){onControl(*m);});
    }
    traj_sub_=create_subscription<plan_interfaces::msg::MincoTrajectory>("/minco_trajectory",10,
      [this](plan_interfaces::msg::MincoTrajectory::ConstSharedPtr m){onTrajectory(*m);});
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/Odometry_to_base_link",rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m){onOdom(*m);});
    timer_=create_wall_timer(std::chrono::milliseconds(10),[this]{tick();});
  }
private:
  friend struct ForwardNodeTestPeer;
  void onControl(const plan_interfaces::msg::NavigationControl &msg){
    control_enabled_=msg.enabled;
    if(!msg.enabled||!msg.discard_previous_path)discard_seen_=false;
    const bool discard_signal=msg.enabled&&msg.discard_previous_path&&
      (!discard_seen_||msg.replacement_goal_id!=discard_goal_id_);
    bool discard_path=false;
    if(discard_signal){
      // This explicit edit names its replacement target. Topic delivery order
      // must not clear that target after its goal or trajectory already arrived.
      const auto replacement=[&](const g1_navigation::NavigationIdentity &id){
        return !msg.replacement_goal_id.empty()&&id.goal==msg.replacement_goal_id;
      };
      discard_seen_=true;discard_goal_id_=msg.replacement_goal_id;
      discard_path=!replacement(active_);
      if(discard_path){tracker_->clear();have_path_=false;active_={};trajectory_stamp_=0;}
      if(!replacement(requested_)){
        have_goal_=false;requested_={};
      }
    }
    if(!msg.enabled||discard_path){
      tracker_->clear();have_path_=false;clearPathDisplay();stop(msg.reason);
    }
    if(!msg.enabled){
      have_goal_=false;requested_={};active_={};paused_goal_pending_=false;
    }else if(paused_goal_pending_&&!msg.replacement_goal_id.empty()&&
             paused_goal_.goal_id==msg.replacement_goal_id){
      // Goal and enable use separate topics. A named explicit enable can
      // apply its already received target without requiring a retransmission.
      const auto goal=paused_goal_;paused_goal_pending_=false;onFusionGoal(goal);
    }
  }
  bool fresh(const rclcpp::Time &stamp,double limit)const{
    const double age=(now()-stamp).seconds();return stamp.nanoseconds()>0&&age>=-0.05&&age<=limit;
  }
  void event(const std::string &state,const std::string &reason,double progress=0,bool requested=false){
    const auto &id=requested?requested_:active_;
    if(!fusion_mode_||id.goal.empty())return;
    plan_interfaces::msg::NavigationEvent msg;msg.header.stamp=now();msg.header.frame_id=world_;
    msg.map_session_id=id.session;msg.goal_id=id.goal;msg.generation=id.generation;msg.control_epoch=id.epoch;
    msg.state=state;msg.reason=reason;msg.progress=requested&&id.goal!=active_.goal?0:progress;
    msg.has_endpoint=have_path_&&(!requested||id.goal==active_.goal);
    msg.endpoint_x=path_goal_.x;msg.endpoint_y=path_goal_.y;event_pub_->publish(msg);
  }
  void onFusionGoal(const plan_interfaces::msg::NavigationGoal &msg){
    const g1_navigation::NavigationIdentity id{msg.map_session_id,msg.goal_id,msg.generation,msg.control_epoch};
    if(msg.header.frame_id!=world_||!std::isfinite(msg.x)||!std::isfinite(msg.y)||
       (msg.has_yaw&&!std::isfinite(msg.yaw)))return;
    if(!control_enabled_){paused_goal_=msg;paused_goal_pending_=true;return;}
    paused_goal_pending_=false;
    requested_=id;requested_has_yaw_=msg.has_yaw;
    requested_goal_={msg.x,msg.y,msg.has_yaw?msg.yaw:0.0};
    goal_stamp_=rclcpp::Time(msg.header.stamp).nanoseconds();have_goal_=true;
    // Keep the current path during planning; its own endpoint stays in Tracker.
  }
  void onGoal(const geometry_msgs::msg::PoseStamped &msg){
    g1_se2::Pose p;const rclcpp::Time stamp(msg.header.stamp);
    if(msg.header.frame_id!=world_||!fresh(stamp,odom_timeout_)||!decode(msg.pose,p)){
      tracker_->clear();have_path_=false;have_goal_=false;clearPathDisplay();stop("invalid_goal");return;
    }
    const bool same=have_goal_&&g1_se2::distance(p,requested_goal_)<0.1&&
      std::abs(g1_se2::wrap(p.yaw-requested_goal_.yaw))<1e-3;
    if(!same){tracker_->clear();have_path_=false;clearPathDisplay();requested_goal_=p;goal_stamp_=stamp.nanoseconds();have_goal_=true;stop("waiting_for_new_goal_trajectory");}
  }
  void onQueueGoal(const plan_interfaces::msg::NavigationGoal &msg){
    if(!queue_identity_gate_.accept(msg.session_id,msg.generation,
      msg.header.stamp.sec,msg.header.stamp.nanosec,now().nanoseconds()))return;
    navigation_session_=msg.session_id;navigation_generation_=msg.generation;completion_sent_=false;
    tracker_->clear();have_path_=false;have_goal_=false;trajectory_stamp_=0;clearPathDisplay();
    if(!msg.active){stop("queue_cancelled");return;}
    // Latched active state may predate this subscriber. Identity, rather than
    // its publication age, gates every MINCO packet in queue mode.
    geometry_msgs::msg::PoseStamped goal;goal.header=msg.header;goal.header.stamp=now();goal.pose=msg.pose;
    onGoal(goal);
  }
  void rejectTrajectory(const std::string &reason){
    // Like classic, ignore an invalid replacement without clearing the current
    // path. The planner owns obstacle checks and replacement generation.
    RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Rejected MINCO replacement: %s",reason.c_str());
    if(fusion_mode_)requestReplan(steadyNow());
    if(!have_path_)stop(reason);
  }
  void onTrajectory(const plan_interfaces::msg::MincoTrajectory &msg){
    const rclcpp::Time stamp(msg.header.stamp);
    if(queue_enabled_&&(msg.navigation_session!=navigation_session_||msg.navigation_generation!=navigation_generation_)){
      rejectTrajectory("queue_trajectory_identity_mismatch");return;
    }
    if(!have_goal_){stop("waiting_for_goal");return;}
    if(fusion_mode_&&!control_enabled_)return;
    if(msg.header.frame_id!=world_||stamp.nanoseconds()<=0||(now()-stamp).seconds()<-.05||
       stamp.nanoseconds()<=trajectory_stamp_||msg.piece_n<=0||msg.piece_n>1000||
       msg.points.size()!=static_cast<size_t>(msg.piece_n-1)||msg.times.size()!=static_cast<size_t>(msg.piece_n)||
       !std::isfinite(msg.terminal_yaw)){rejectTrajectory("invalid_trajectory");return;}
    if(!queue_enabled_&&have_goal_&&stamp.nanoseconds()<goal_stamp_){rejectTrajectory("old_goal_trajectory");return;}
    MincoTraj_Params params;params.pieceNum=msg.piece_n;
    params.points.resize(2,msg.piece_n-1);params.times.resize(msg.piece_n);
    for(int i=0;i<2;++i){
      params.headPVA(i,0)=msg.head_position[i];params.headPVA(i,1)=msg.head_velocity[i];params.headPVA(i,2)=msg.head_acceleration[i];
      params.tailPVA(i,0)=msg.tail_position[i];params.tailPVA(i,1)=msg.tail_velocity[i];params.tailPVA(i,2)=msg.tail_acceleration[i];
    }
    for(int i=0;i<msg.piece_n-1;++i){params.points(0,i)=msg.points[i].x;params.points(1,i)=msg.points[i].y;}
    for(int i=0;i<msg.piece_n;++i)params.times[i]=msg.times[i];
    if(!params.headPVA.allFinite()||!params.tailPVA.allFinite()||!params.points.allFinite()||
       !params.times.allFinite()||(params.times.array()<=0).any()){rejectTrajectory("invalid_trajectory_values");return;}
    const g1_se2::Pose endpoint{msg.tail_position[0],msg.tail_position[1],msg.terminal_yaw};
    if(have_goal_&&(g1_se2::distance(endpoint,requested_goal_)>endpoint_tolerance_||
       ((!fusion_mode_||requested_has_yaw_)&&std::abs(g1_se2::wrap(endpoint.yaw-requested_goal_.yaw))>1e-3))){
      rejectTrajectory("trajectory_goal_mismatch");return;
    }
    minco::MINCO_S3NU solver;Trajectory<5,2> trajectory;
    solver.setConditions(params.headPVA,params.tailPVA,params.pieceNum);
    solver.setParameters(params.points,params.times);solver.getTrajectory(trajectory);
    const double duration=trajectory.getTotalDuration();
    if(!std::isfinite(duration)||duration<=0||duration>1000){rejectTrajectory("invalid_trajectory_duration");return;}
    const int samples=static_cast<int>(std::clamp(std::ceil(duration*std::max(20.0,tracker_speed()/sample_spacing_)),2.0,20000.0));
    std::vector<g1_forward::Point> path;path.reserve(samples+1);
    for(int i=0;i<=samples;++i){const auto position=trajectory.getPos(duration*i/samples);
      if(!position.allFinite()){rejectTrajectory("invalid_trajectory_sample");return;}
      if(path.empty()||std::hypot(path.back().x-position.x(),path.back().y-position.y())>1e-4)
        path.push_back({position.x(),position.y()});}
    const bool same_goal=have_path_&&(!fusion_mode_||active_.goal==requested_.goal);
    if(!tracker_->setPath(std::move(path),endpoint,same_goal,
                         !fusion_mode_||requested_has_yaw_,fusion_mode_&&have_path_)){rejectTrajectory("invalid_trajectory_geometry");return;}
    path_goal_=endpoint;trajectory_stamp_=stamp.nanoseconds();
    endpoint_adjustment_=have_goal_?g1_se2::distance(endpoint,requested_goal_):0;
    have_path_=true;last_progress_=0;
    if(fusion_mode_)active_=requested_;
    publishPath();event("tracking","trajectory_activated");
  }
  double tracker_speed()const{return tracker_speed_;}
  void onOdom(const nav_msgs::msg::Odometry &msg){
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
  void tick(){
    const double begin=steadyNow();
    const auto stamp=now();
    const double dt=last_tick_>0?std::clamp(begin-last_tick_,0.001,0.05):0.01;
    last_tick_=begin;
    if(last_clock_&&stamp.nanoseconds()<last_clock_){tracker_->clear();have_path_=false;have_goal_=false;
      clearPathDisplay();odom_valid_=false;odom_stamp_=0;
      trajectory_stamp_=0;last_clock_=stamp.nanoseconds();stop("clock_reversed");return;}
    last_clock_=stamp.nanoseconds();
    if(fusion_mode_&&!control_enabled_){stop("automatic_control_disabled");return;}
    if(!odom_valid_||begin-odom_received_>odom_timeout_||!fresh(rclcpp::Time(odom_stamp_,RCL_ROS_TIME),odom_timeout_)){
      stop("stale_odometry");return;}
    if(!have_goal_){stop("waiting_for_goal");return;}
    if(!have_path_){stop("waiting_for_trajectory");return;}
    const double age=std::max(0.0,(stamp-rclcpp::Time(odom_stamp_,RCL_ROS_TIME)).seconds());
    const auto current=g1_se2::advance(odom_pose_,velocity_[0],velocity_[1],velocity_[2],age);
    const auto result=tracker_->step(current,dt,velocity_[2]);
    last_progress_=result.progress;
    if(result.replan)requestReplan(begin);
    if(fusion_mode_&&begin-last_event_>=0.2){
      last_event_=begin;event(result.reason=="goal_reached"?"reached":"tracking",result.reason,result.progress);
    }
    publish(result,1000.0*(steadyNow()-begin));
  }
  void requestReplan(double now_steady){
    if(now_steady-last_replan_>=replan_cooldown_){replan_pub_->publish(std_msgs::msg::Empty());last_replan_=now_steady;}
  }
  void stop(const std::string &reason){tracker_->stop();g1_forward::Output result;result.reason=reason;publish(result,0);}
  void publish(const g1_forward::Output &result,double elapsed_ms){
    plan_interfaces::msg::CmdVelOri command;command.header.stamp=now();command.header.frame_id=body_;
    command.v_x=result.vx;command.v_y=0;command.v_yaw=result.yaw;command.ori_yaw=result.heading_error;
    if(fusion_mode_){
      command.fusion_valid=control_enabled_;
      command.map_session_id=active_.session;command.goal_id=active_.goal;
      command.generation=active_.generation;command.control_epoch=active_.epoch;
    }
    cmd_pub_->publish(command);
    if(queue_enabled_&&have_goal_&&!completion_sent_&&result.reason=="goal_reached"){
      plan_interfaces::msg::NavigationProgress progress;progress.header.stamp=now();progress.header.frame_id=world_;
      progress.session_id=navigation_session_;progress.generation=navigation_generation_;
      progress.reached=true;progress.reason=result.reason;progress_pub_->publish(progress);completion_sent_=true;
    }
    const double instant=steadyNow();
    if(result.reason==last_reason_&&instant-last_status_<0.1)return;
    last_reason_=result.reason;last_status_=instant;
    std::ostringstream ss;ss<<"{\"mode\":\""<<result.mode
      <<"\",\"reason\":\""<<result.reason<<"\",\"progress_m\":"<<result.progress
      <<",\"reference_yaw\":"<<result.reference_yaw<<",\"deviation_m\":"<<result.deviation
      <<",\"heading_error_rad\":"<<result.heading_error<<",\"curvature_m_inv\":"<<result.curvature
      <<",\"command_vx_m_s\":"<<result.vx<<",\"command_yaw_rad_s\":"<<result.yaw
      <<",\"speed_limit_m_s\":"<<result.speed_limit
      <<",\"endpoint_adjustment_m\":"<<endpoint_adjustment_<<",\"compute_ms\":"<<elapsed_ms<<"}";
    std_msgs::msg::String status;status.data=ss.str();status_pub_->publish(status);
    // Preserve a low-rate pose/command trace in the normal ROS log for field
    // diagnosis. Publishing status alone leaves no history after the session.
    RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,
      "forward_control mode=%s reason=%s pose=(%.3f,%.3f,%.3f) goal=(%.3f,%.3f) "
      "heading_error=%.3f vx=%.3f yaw_cmd=%.3f yaw_measured=%.3f progress=%.3f",
      result.mode.c_str(),result.reason.c_str(),odom_pose_.x,odom_pose_.y,odom_pose_.yaw,
      path_goal_.x,path_goal_.y,result.heading_error,result.vx,result.yaw,velocity_[2],result.progress);
  }
  void publishPath(){
    nav_msgs::msg::Path path;path.header.stamp=now();path.header.frame_id=world_;
    visualization_msgs::msg::Marker marker;marker.header=path.header;marker.ns="received_trajectory";
    marker.id=0;marker.type=visualization_msgs::msg::Marker::LINE_STRIP;marker.action=visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w=1;marker.scale.x=0.04;marker.color.r=0.1;marker.color.g=0.8;marker.color.b=0.8;marker.color.a=1;
    for(const auto &p:tracker_->path()){
      geometry_msgs::msg::PoseStamped pose;pose.header=path.header;pose.pose.position.x=p.x;pose.pose.position.y=p.y;
      pose.pose.orientation.z=std::sin(p.heading/2);pose.pose.orientation.w=std::cos(p.heading/2);path.poses.push_back(pose);
      geometry_msgs::msg::Point point;point.x=p.x;point.y=p.y;marker.points.push_back(point);
    }
    path_pub_->publish(path);if(fusion_mode_)active_path_pub_->publish(path);received_pub_->publish(marker);marker.ns="planned_trajectory";planned_pub_->publish(marker);
  }
  void clearPathDisplay(){
    nav_msgs::msg::Path path;path.header.stamp=now();path.header.frame_id=world_;path_pub_->publish(path);if(fusion_mode_)active_path_pub_->publish(path);
    visualization_msgs::msg::Marker marker;marker.header=path.header;marker.id=0;
    marker.action=visualization_msgs::msg::Marker::DELETE;
    marker.ns="received_trajectory";received_pub_->publish(marker);
    marker.ns="planned_trajectory";planned_pub_->publish(marker);
  }
  bool fusion_mode_{false},requested_has_yaw_{true};
  double last_event_{0},last_progress_{0};
  bool control_enabled_{true},paused_goal_pending_{false};
  plan_interfaces::msg::NavigationGoal paused_goal_;
  g1_navigation::NavigationIdentity requested_,active_;
  bool discard_seen_{false};std::string discard_goal_id_;
  rclcpp::Publisher<plan_interfaces::msg::NavigationEvent>::SharedPtr event_pub_;
  rclcpp::Subscription<plan_interfaces::msg::NavigationGoal>::SharedPtr fusion_goal_sub_;
  rclcpp::Subscription<plan_interfaces::msg::NavigationControl>::SharedPtr control_sub_;
  std::unique_ptr<g1_forward::Tracker> tracker_;
  g1_se2::Pose odom_pose_,requested_goal_,path_goal_;std::array<double,3>velocity_{};
  std::string world_,body_;double odom_timeout_,replan_cooldown_,endpoint_tolerance_,sample_spacing_,tracker_speed_;
  double odom_received_{0},last_replan_{0},last_tick_{0},last_status_{0};
  std::string last_reason_;
  double endpoint_adjustment_{0};
  std::int64_t odom_stamp_{0},goal_stamp_{0},last_clock_{0},trajectory_stamp_{0};
  bool odom_valid_{false},have_path_{false},have_goal_{false};
  plan_interfaces::NavigationIdentityGate queue_identity_gate_;
  bool queue_enabled_{false},completion_sent_{false};std::string navigation_session_;std::uint64_t navigation_generation_{};
  rclcpp::Subscription<plan_interfaces::msg::NavigationGoal>::SharedPtr queue_goal_sub_;
  rclcpp::Publisher<plan_interfaces::msg::NavigationProgress>::SharedPtr progress_pub_;
  rclcpp::Publisher<plan_interfaces::msg::CmdVelOri>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_,active_path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr received_pub_,planned_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr replan_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<plan_interfaces::msg::MincoTrajectory>::SharedPtr traj_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
#ifndef G1_FORWARD_NODE_TEST
int main(int argc,char **argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<ForwardPathNode>());}catch(const std::exception &e){
  RCLCPP_FATAL(rclcpp::get_logger("forward_path_tracking"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;}
#endif
