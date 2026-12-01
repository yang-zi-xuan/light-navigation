#include "mpc_tracking/forward_tracker.hpp"
#include "mpc_tracking/planar_velocity.hpp"
#include "gcopter/minco.hpp"
#include "gcopter/traj_representation.hpp"
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <plan_interfaces/msg/minco_trajectory.hpp>
#include <plan_interfaces/msg/navigation_goal.hpp>
#include <plan_interfaces/navigation_identity.hpp>
#include <plan_interfaces/msg/navigation_progress.hpp>
#include <plan_interfaces/msg/navigation_queue_state.hpp>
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
#include <iomanip>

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
    // Intermediate waypoints are passed, not reached: the queue advances at the pass
    // radius and the robot keeps moving on its current path until the next segment's
    // trajectory replaces it. The final goal keeps the original stop and alignment.
    pass_enabled_=declare_parameter("forward.pass_through_intermediates",true);
    pass_radius_=declare_parameter("forward.pass_radius_m",0.4);
    pass_hold_s_=declare_parameter("forward.pass_hold_s",1.0);
    world_=declare_parameter("frames.world",std::string("map"));
    body_=declare_parameter("frames.body",std::string("g1_base_link"));
    if(odom_timeout_<=0||replan_cooldown_<=0||endpoint_tolerance_<0||
       sample_spacing_<=0||sample_spacing_>0.2||world_.empty()||body_.empty()||
       !std::isfinite(pass_radius_)||pass_radius_<c.stop_radius||!std::isfinite(pass_hold_s_)||pass_hold_s_<=0)
      throw std::invalid_argument("invalid forward node parameters");
    stop_radius_=c.stop_radius;
    cmd_pub_=create_publisher<plan_interfaces::msg::CmdVelOri>("/g1/cmd_vel_ori",10);
    status_pub_=create_publisher<std_msgs::msg::String>("/g1/controller/status",10);
    path_pub_=create_publisher<nav_msgs::msg::Path>("/g1/controller/reference_path",rclcpp::QoS(1).reliable().transient_local());
    received_pub_=create_publisher<visualization_msgs::msg::Marker>("/g1/controller/received_trajectory",rclcpp::QoS(1).reliable().transient_local());
    planned_pub_=create_publisher<visualization_msgs::msg::Marker>("/g1/controller/planned_trajectory",rclcpp::QoS(1).reliable().transient_local());
    replan_pub_=create_publisher<std_msgs::msg::Empty>("/force_replan",10);
    rcl_interfaces::msg::ParameterDescriptor queue_descriptor;
    queue_descriptor.description="Use generation-tagged commands from the sole waypoint queue; startup only.";
    queue_enabled_=declare_parameter("queue.enabled",false,queue_descriptor);
    progress_pub_=create_publisher<plan_interfaces::msg::NavigationProgress>("/g1/navigation/progress",10);
    if(queue_enabled_) {
      queue_goal_sub_=create_subscription<plan_interfaces::msg::NavigationGoal>("/g1/navigation/active_goal",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](plan_interfaces::msg::NavigationGoal::ConstSharedPtr m){onQueueGoal(*m);});
      // An appended final turns the executing final into an intermediate without a new
      // generation; the queue state reports that change for the same identity.
      queue_state_sub_=create_subscription<plan_interfaces::msg::NavigationQueueState>("/g1/navigation/queue_state",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](plan_interfaces::msg::NavigationQueueState::ConstSharedPtr m){onQueueState(*m);});
    }
    else
      goal_sub_=create_subscription<geometry_msgs::msg::PoseStamped>("/g1/goal_pose",10,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){onGoal(*m);});
    traj_sub_=create_subscription<plan_interfaces::msg::MincoTrajectory>("/minco_trajectory",10,
      [this](plan_interfaces::msg::MincoTrajectory::ConstSharedPtr m){onTrajectory(*m);});
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/Odometry_to_base_link",rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m){onOdom(*m);});
    timer_=create_wall_timer(std::chrono::milliseconds(10),[this]{tick();});
  }
private:
  friend struct ForwardNodeTestPeer;
  bool fresh(const rclcpp::Time &stamp,double limit)const{
    const double age=(now()-stamp).seconds();return stamp.nanoseconds()>0&&age>=-0.05&&age<=limit;
  }
  void onGoal(const geometry_msgs::msg::PoseStamped &msg){
    if(!queue_enabled_)requested_has_yaw_=true;
    g1_se2::Pose p;const rclcpp::Time stamp(msg.header.stamp);
    if(msg.header.frame_id!=world_||!fresh(stamp,odom_timeout_)||!decode(msg.pose,p)){
      passing_=false;tracker_->clear();have_path_=false;have_goal_=false;clearPathDisplay();stop("invalid_goal");return;
    }
    const bool same=have_goal_&&g1_se2::distance(p,requested_goal_)<0.1&&
      std::abs(g1_se2::wrap(p.yaw-requested_goal_.yaw))<1e-3;
    if(!same){
      requested_goal_=p;goal_stamp_=stamp.nanoseconds();have_goal_=true;
      // While passing an intermediate the current path keeps the robot moving until
      // the next segment's trajectory replaces it; otherwise wait for it at rest.
      if(!passing_){tracker_->clear();have_path_=false;clearPathDisplay();stop("waiting_for_new_goal_trajectory");}
    }
  }
  void onQueueState(const plan_interfaces::msg::NavigationQueueState &msg){
    queue_state_session_=msg.session_id;queue_state_generation_=msg.generation;
    queue_state_intermediate_=msg.has_final&&!msg.completed&&!msg.intermediates.empty()&&
      msg.active_id==msg.intermediates.front().id;
  }
  bool intermediateGoal()const{
    if(queue_state_session_==navigation_session_&&queue_state_generation_==navigation_generation_)
      return queue_state_intermediate_;
    return goal_intermediate_;
  }
  void onQueueGoal(const plan_interfaces::msg::NavigationGoal &msg){
    if(!queue_identity_gate_.accept(msg.session_id,msg.generation,
      msg.header.stamp.sec,msg.header.stamp.nanosec,now().nanoseconds()))return;
    // Carry the current path across the switch only when an intermediate was just
    // passed and the queue moved on to its next point in the same session.
    const bool carry=passing_&&msg.active&&have_path_&&msg.session_id==navigation_session_;
    navigation_session_=msg.session_id;navigation_generation_=msg.generation;completion_sent_=false;
    navigation_goal_id_=msg.waypoint_id;navigation_epoch_=msg.control_epoch;
    requested_has_yaw_=msg.queue_has_yaw;goal_intermediate_=msg.intermediate;trajectory_stamp_=0;
    if(!carry){passing_=false;tracker_->clear();have_path_=false;have_goal_=false;clearPathDisplay();}
    if(!msg.active){passing_=false;tracker_->clear();have_path_=false;have_goal_=false;clearPathDisplay();
      stop("queue_cancelled");return;}
    // Latched active state may predate this subscriber. Identity, rather than
    // its publication age, gates every MINCO packet in queue mode.
    geometry_msgs::msg::PoseStamped goal;goal.header=msg.header;goal.header.stamp=now();goal.pose=msg.pose;
    onGoal(goal);
  }
  void rejectTrajectory(const std::string &reason){
    // Reject a bad replacement without inserting a zero into a valid same-goal
    // path. Continued execution requires fresh odometry and a matching goal.
    RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Rejected MINCO replacement: %s",reason.c_str());
    if(!have_path_)stop(reason);
  }
  void onTrajectory(const plan_interfaces::msg::MincoTrajectory &msg){
    const rclcpp::Time stamp(msg.header.stamp);
    if(queue_enabled_&&(msg.navigation_session!=navigation_session_||msg.navigation_generation!=navigation_generation_)){
      rejectTrajectory("queue_trajectory_identity_mismatch");return;
    }
    if(!have_goal_){stop("waiting_for_goal");return;}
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
       (requested_has_yaw_&&std::abs(g1_se2::wrap(endpoint.yaw-requested_goal_.yaw))>1e-3))){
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
    const bool same_goal=have_path_;
    if(!tracker_->setPath(std::move(path),endpoint,same_goal,requested_has_yaw_)){rejectTrajectory("invalid_trajectory_geometry");return;}
    path_goal_=endpoint;trajectory_stamp_=stamp.nanoseconds();
    endpoint_adjustment_=have_goal_?g1_se2::distance(endpoint,requested_goal_):0;
    have_path_=true;publishPath();
    // The next segment's trajectory has replaced the passed intermediate's path.
    if(passing_&&navigation_generation_!=pass_generation_)passing_=false;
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
    if(last_clock_&&stamp.nanoseconds()<last_clock_){passing_=false;tracker_->clear();have_path_=false;have_goal_=false;
      clearPathDisplay();odom_valid_=false;odom_stamp_=0;
      trajectory_stamp_=0;last_clock_=stamp.nanoseconds();stop("clock_reversed");return;}
    last_clock_=stamp.nanoseconds();
    if(!odom_valid_||begin-odom_received_>odom_timeout_||!fresh(rclcpp::Time(odom_stamp_,RCL_ROS_TIME),odom_timeout_)){
      passing_=false;stop("stale_odometry");return;}
    if(!have_goal_){passing_=false;stop("waiting_for_goal");return;}
    if(!have_path_){passing_=false;stop("waiting_for_trajectory");return;}
    const double age=std::max(0.0,(stamp-rclcpp::Time(odom_stamp_,RCL_ROS_TIME)).seconds());
    const auto current=g1_se2::advance(odom_pose_,velocity_[0],velocity_[1],velocity_[2],age);
    if(!passing_&&pass_enabled_&&queue_enabled_&&!completion_sent_&&intermediateGoal()&&
       std::min(g1_se2::distance(current,requested_goal_),g1_se2::distance(current,path_goal_))<=pass_radius_){
      // Passed, not reached: no stop and no terminal alignment at an intermediate.
      passing_=true;pass_started_=begin;pass_generation_=navigation_generation_;
      publishProgress("waypoint_passed");
    }
    if(passing_&&begin-pass_started_>pass_hold_s_){
      passing_=false;
      if(navigation_generation_==pass_generation_)completion_sent_=false;  // queue never moved on: arrive normally
      else{tracker_->clear();have_path_=false;clearPathDisplay();stop("pass_next_trajectory_timeout");return;}
    }
    if(passing_&&g1_se2::distance(current,path_goal_)<=stop_radius_+0.05){
      // The old path is used up before the next trajectory arrived: hold course and speed.
      g1_forward::Output coast;coast.vx=last_vx_;coast.mode="passing";coast.reason="passing_waypoint";
      publish(coast,1000.0*(steadyNow()-begin));return;
    }
    auto result=tracker_->step(current,dt,velocity_[2]);
    if(result.replan)requestReplan(begin);
    if(passing_){result.mode="passing";if(result.reason=="goal_reached")result.reason="passing_waypoint";}
    publish(result,1000.0*(steadyNow()-begin));
  }
  void publishProgress(const std::string &reason){
    plan_interfaces::msg::NavigationProgress progress;progress.header.stamp=now();progress.header.frame_id=world_;
    progress.session_id=navigation_session_;progress.generation=navigation_generation_;
    progress.reached=true;progress.reason=reason;progress_pub_->publish(progress);completion_sent_=true;
  }
  void requestReplan(double now_steady){
    if(now_steady-last_replan_>=replan_cooldown_){replan_pub_->publish(std_msgs::msg::Empty());last_replan_=now_steady;}
  }
  void stop(const std::string &reason){tracker_->stop();g1_forward::Output result;result.reason=reason;publish(result,0);}
  void publish(const g1_forward::Output &result,double elapsed_ms){
    plan_interfaces::msg::CmdVelOri command;command.header.stamp=now();command.header.frame_id=body_;
    command.v_x=result.vx;command.v_y=0;command.v_yaw=result.yaw;command.ori_yaw=result.heading_error;
    command.map_session_id=navigation_session_;command.goal_id=navigation_goal_id_;
    command.generation=navigation_generation_;command.control_epoch=navigation_epoch_;
    command.fusion_valid=odom_valid_&&fresh(rclcpp::Time(odom_stamp_,RCL_ROS_TIME),odom_timeout_)&&
      steadyNow()-odom_received_<=odom_timeout_;
    cmd_pub_->publish(command);last_vx_=result.vx;
    if(queue_enabled_&&have_goal_&&!completion_sent_&&result.reason=="goal_reached")publishProgress(result.reason);
    const double instant=steadyNow();
    if(result.reason==last_reason_&&instant-last_status_<0.1)return;
    last_reason_=result.reason;last_status_=instant;
    std::ostringstream ss;ss<<"{\"session_id\":"<<std::quoted(navigation_session_)
      <<",\"generation\":"<<navigation_generation_
      <<",\"has_goal\":"<<(have_goal_?"true":"false")
      <<",\"has_path\":"<<(have_path_?"true":"false")
      <<",\"passing\":"<<(passing_?"true":"false")
      <<",\"mode\":\""<<result.mode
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
    path_pub_->publish(path);received_pub_->publish(marker);marker.ns="planned_trajectory";planned_pub_->publish(marker);
  }
  void clearPathDisplay(){
    nav_msgs::msg::Path path;path.header.stamp=now();path.header.frame_id=world_;path_pub_->publish(path);
    visualization_msgs::msg::Marker marker;marker.header=path.header;marker.id=0;
    marker.action=visualization_msgs::msg::Marker::DELETE;
    marker.ns="received_trajectory";received_pub_->publish(marker);
    marker.ns="planned_trajectory";planned_pub_->publish(marker);
  }
  std::unique_ptr<g1_forward::Tracker> tracker_;
  g1_se2::Pose odom_pose_,requested_goal_,path_goal_;std::array<double,3>velocity_{};
  std::string world_,body_;double odom_timeout_,replan_cooldown_,endpoint_tolerance_,sample_spacing_,tracker_speed_;
  double odom_received_{0},last_replan_{0},last_tick_{0},last_status_{0};
  std::string last_reason_;
  double endpoint_adjustment_{0};
  std::int64_t odom_stamp_{0},goal_stamp_{0},last_clock_{0},trajectory_stamp_{0};
  bool odom_valid_{false},have_path_{false},have_goal_{false},requested_has_yaw_{true};
  plan_interfaces::NavigationIdentityGate queue_identity_gate_;
  bool queue_enabled_{false},completion_sent_{false};std::string navigation_session_,navigation_goal_id_;std::uint64_t navigation_generation_{},navigation_epoch_{};
  bool pass_enabled_{true},passing_{false},goal_intermediate_{false},queue_state_intermediate_{false};
  double pass_radius_{0.4},pass_hold_s_{1.0},pass_started_{0},stop_radius_{0.4},last_vx_{0};
  std::uint64_t pass_generation_{},queue_state_generation_{};std::string queue_state_session_;
  rclcpp::Subscription<plan_interfaces::msg::NavigationQueueState>::SharedPtr queue_state_sub_;
  rclcpp::Subscription<plan_interfaces::msg::NavigationGoal>::SharedPtr queue_goal_sub_;
  rclcpp::Publisher<plan_interfaces::msg::NavigationProgress>::SharedPtr progress_pub_;
  rclcpp::Publisher<plan_interfaces::msg::CmdVelOri>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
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
