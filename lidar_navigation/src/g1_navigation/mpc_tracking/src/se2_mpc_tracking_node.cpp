#include "mpc_tracking/se2_controller.hpp"
#include "mpc_tracking/planar_velocity.hpp"
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <plan_interfaces/msg/se2_path.hpp>
#include <plan_interfaces/msg/dynamic_obstacle_array.hpp>
#include <plan_interfaces/msg/cmd_vel_ori.hpp>
#include <sdf_interfaces/msg/sdf_map.hpp>
#include <sdf_interfaces/msg/sdf_observation.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <sstream>

namespace {
double monotonicNow() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
bool decodePose(const geometry_msgs::msg::Pose &input,g1_se2::Pose &output) {
  const auto &v=input.orientation;Eigen::Quaterniond q(v.w,v.x,v.y,v.z);
  if(!q.coeffs().allFinite()||q.norm()<1e-6||!std::isfinite(input.position.z))return false;q.normalize();
  const auto forward=q*Eigen::Vector3d::UnitX();
  if(std::hypot(forward.x(),forward.y())<1e-3)return false;
  output={input.position.x,input.position.y,
    std::atan2(2*(q.w()*q.z()+q.x()*q.y()),1-2*(q.y()*q.y()+q.z()*q.z()))};
  return g1_se2::finite(output);
}
std::string jsonEscape(const std::string &value) {
  std::string escaped;
  for(unsigned char c:value) {
    if(c=='"'||c=='\\')escaped.push_back('\\');
    if(c>=0x20)escaped.push_back(static_cast<char>(c));
  }
  return escaped;
}
}

class Se2MpcNode : public rclcpp::Node {
public:
  Se2MpcNode():Node("g1_se2_mpc_tracking") {
    g1_se2::ControllerConfig c;
    c.dt=declare_parameter("se2.dt",c.dt);c.horizon=declare_parameter("se2.horizon",c.horizon);
    c.timer_interval=declare_parameter("controller.timer_interval",c.timer_interval);
    c.tau_forward=declare_parameter("se2.response_tau_forward_s",c.tau_forward);
    c.tau_lateral=declare_parameter("se2.response_tau_lateral_s",c.tau_lateral);
    c.tau_yaw=declare_parameter("se2.response_tau_yaw_s",c.tau_yaw);
    c.delay=declare_parameter("se2.command_delay_s",c.delay);
    c.min_forward=declare_parameter("controller.min_lin_vel",c.min_forward);
    c.max_forward=declare_parameter("encoder.forward_speed_mps",c.max_forward);
    c.max_yaw=declare_parameter("encoder.yaw_speed_rad_s",c.max_yaw);
    c.stop_radius=declare_parameter("controller.stop_threshold",c.stop_radius);
    c.yaw_tolerance=declare_parameter("controller.final_yaw_tolerance_deg",15.0)*g1_se2::pi/180;
    c.final_yaw_kp=declare_parameter("controller.final_yaw_kp",c.final_yaw_kp);
    c.final_yaw_max=declare_parameter("controller.final_yaw_rate_max",c.final_yaw_max);
    const double mass=declare_parameter("mpc.mass",20.0),force=declare_parameter("mpc.max_force",100.0);
    const double inertia=declare_parameter("mpc.inertial_z",1.0),torque=declare_parameter("mpc.max_torque",0.6);
    if(!std::isfinite(mass)||mass<=0||!std::isfinite(inertia)||inertia<=0)
      throw std::invalid_argument("invalid equivalent response mass/inertia");
    c.max_acceleration=force/mass;c.max_yaw_acceleration=torque/inertia;
    c.max_yaw_command_rate=declare_parameter("se2.max_yaw_command_rate_rad_s2",c.max_yaw_acceleration);
    c.radius=declare_parameter("gcopter.SafeDisMag",0.6);
    c.projection_window=declare_parameter("se2.projection_window_m",c.projection_window);
    c.max_path_error=declare_parameter("se2.max_path_error_m",c.max_path_error);
    c.budget_ms=declare_parameter("se2.solve_budget_ms",c.budget_ms);
    c.search_rounds=declare_parameter("se2.search_rounds",c.search_rounds);
    c.contour_weight=declare_parameter("se2.weight_contour",c.contour_weight);
    c.lag_weight=declare_parameter("se2.weight_lag",c.lag_weight);
    c.heading_weight=declare_parameter("se2.weight_heading",c.heading_weight);
    c.lateral_weight=declare_parameter("se2.weight_lateral",c.lateral_weight);
    c.command_delta_weight=declare_parameter("se2.weight_command_delta",c.command_delta_weight);
    c.yaw_delta_weight=declare_parameter("se2.weight_yaw_delta",c.yaw_delta_weight);
    c.progress_weight=declare_parameter("se2.weight_progress",c.progress_weight);
    c.dynamic_model_margin=declare_parameter("dynamic.model_margin_m",c.dynamic_model_margin);
    c.dynamic_avoidance_buffer=declare_parameter("dynamic.avoidance_buffer_m",c.dynamic_avoidance_buffer);
    c.dynamic_avoidance_weight=declare_parameter("dynamic.avoidance_weight",c.dynamic_avoidance_weight);
    controller_=std::make_unique<g1_se2::ResponseController>(c);
    odom_timeout_=declare_parameter("controller.odom_timeout_s",0.5);
    map_timeout_=declare_parameter("se2.map_timeout_s",1.0);
    path_timeout_=declare_parameter("se2.path_timeout_s",2.0);
    dynamic_enabled_=declare_parameter("dynamic.enabled",true);
    dynamic_timeout_=declare_parameter("dynamic.timeout_s",0.5);
    dynamic_.horizon=declare_parameter("dynamic.horizon_s",2.0);
    world_=declare_parameter("frames.world",std::string("map"));
    body_=declare_parameter("frames.body",std::string("g1_base_link"));
    for(double timeout:{odom_timeout_,map_timeout_,path_timeout_,dynamic_timeout_,dynamic_.horizon})
      if(!std::isfinite(timeout)||timeout<=0)throw std::invalid_argument("invalid freshness timeout");
    if(world_.empty()||body_.empty())throw std::invalid_argument("empty controller frame");
    command_pub_=create_publisher<plan_interfaces::msg::CmdVelOri>("/g1/cmd_vel_ori",rclcpp::QoS(1).reliable());
    velocity_pub_=create_publisher<geometry_msgs::msg::TwistStamped>("/g1/mpc/map_velocity",10);
    status_pub_=create_publisher<std_msgs::msg::String>("/g1/se2_controller/status",10);
    prediction_pub_=create_publisher<visualization_msgs::msg::Marker>("/g1/controller/planned_trajectory",10);
    path_prediction_pub_=create_publisher<nav_msgs::msg::Path>("/g1/se2_prediction",1);
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/Odometry_to_base_link",rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg){onOdom(*msg);});
    map_sub_=create_subscription<sdf_interfaces::msg::SdfMap>("/sdf_map",rclcpp::QoS(1).reliable().transient_local(),
      [this](sdf_interfaces::msg::SdfMap::ConstSharedPtr msg){
        const rclcpp::Time stamp(msg->header.stamp);
        if(msg->header.frame_id!=world_||stamp.nanoseconds()<=0||(now()-stamp).seconds()<-.05||
           (map_valid_&&msg->revision<=map_revision_))return;
        map_valid_=map_.assign(msg->map_size.x,msg->map_size.y,msg->origin.x,msg->origin.y,msg->scale,msg->sdf);
        if(map_valid_) {
          map_revision_=msg->revision;map_stamp_=stamp.nanoseconds();
          // A retained grid is usable geometry even when its old observation
          // cannot authorize motion. Only fresh matching observations renew it.
          map_received_=freshStamp(stamp,map_timeout_)?monotonicNow():0;
          if(observation_revision_==map_revision_&&observation_stamp_>map_stamp_&&
             freshStamp(rclcpp::Time(observation_stamp_,RCL_ROS_TIME),map_timeout_)) {
            map_stamp_=observation_stamp_;map_received_=observation_received_;
          }
        }
        else publishZero("invalid_map");
      });
    map_observation_sub_=create_subscription<sdf_interfaces::msg::SdfObservation>("/g1/sdf_observation",rclcpp::QoS(1).best_effort(),
      [this](sdf_interfaces::msg::SdfObservation::ConstSharedPtr msg){
        const rclcpp::Time stamp(msg->header.stamp);
        if(msg->header.frame_id!=world_||!freshStamp(stamp,map_timeout_)||stamp.nanoseconds()<=observation_stamp_)return;
        observation_revision_=msg->revision;observation_stamp_=stamp.nanoseconds();observation_received_=monotonicNow();
        // A new revision heartbeat can precede its full grid. It cannot refresh
        // the old grid; keep the last verified revision only until its timeout.
        if(map_valid_&&msg->revision==map_revision_&&msg->header.frame_id==world_&&
           stamp.nanoseconds()>map_stamp_&&freshStamp(stamp,map_timeout_)) {
          map_stamp_=stamp.nanoseconds();map_received_=monotonicNow();
        }
      });
    path_sub_=create_subscription<plan_interfaces::msg::Se2Path>("/g1/se2_path",rclcpp::QoS(1).reliable(),
      [this](plan_interfaces::msg::Se2Path::ConstSharedPtr msg){onPath(*msg);});
    dynamic_sub_=create_subscription<plan_interfaces::msg::DynamicObstacleArray>("/g1/dynamic_obstacles",rclcpp::QoS(1).best_effort(),
      [this](plan_interfaces::msg::DynamicObstacleArray::ConstSharedPtr msg){onDynamic(*msg);});
    timer_=create_wall_timer(std::chrono::duration<double>(c.timer_interval),[this]{tick();});
    RCLCPP_WARN(get_logger(),"SE2 response parameters are nominal and not identified; no RL or SDK session is created");
  }
private:
  void onDynamic(const plan_interfaces::msg::DynamicObstacleArray &msg) {
    if(!dynamic_enabled_)return;
    const rclcpp::Time stamp(msg.header.stamp);
    if(!msg.valid || msg.header.frame_id!=world_ || !freshStamp(stamp,dynamic_timeout_) ||
       stamp.nanoseconds()<dynamic_stamp_ || msg.obstacles.size()>128) {
      dynamic_valid_=false;publishZero(!msg.valid?"dynamic_invalid_"+msg.reason:"invalid_dynamic_input");return;
    }
    // Heartbeats of one source observation cannot refresh measurement liveness.
    if(stamp.nanoseconds()==dynamic_stamp_)return;
    g1_se2::DynamicScene next;next.horizon=dynamic_.horizon;
    next.age=std::max(0.0,(now()-stamp).seconds());
    for(const auto &o:msg.obstacles) {
      if(!std::isfinite(o.center.z)||!std::isfinite(o.velocity.z)) {
        dynamic_valid_=false;publishZero("invalid_dynamic_3d_values");return;
      }
      next.obstacles.push_back({o.id,o.center.x,o.center.y,o.velocity.x,o.velocity.y,o.radius,o.uncertainty_radius,o.velocity_uncertainty});
    }
    if(!next.valid()){dynamic_valid_=false;publishZero("invalid_dynamic_scene");return;}
    dynamic_=std::move(next);dynamic_stamp_=stamp.nanoseconds();dynamic_received_=monotonicNow();dynamic_valid_=true;
  }
  bool freshStamp(const rclcpp::Time &stamp,double timeout) const {
    const double age=(now()-stamp).seconds();return stamp.nanoseconds()>0&&age>=-0.05&&age<=timeout;
  }
  void onOdom(const nav_msgs::msg::Odometry &msg) {
    const rclcpp::Time stamp(msg.header.stamp);
    auto next=state_;
    if(msg.header.frame_id!=world_||msg.child_frame_id!=body_||!freshStamp(stamp,odom_timeout_)||
       (odom_stamp_ && stamp.nanoseconds()<=odom_stamp_)||!decodePose(msg.pose.pose,next.pose)) {
      odom_valid_=false;publishZero("invalid_odometry");return;
    }
    try {
      const auto &q=msg.pose.pose.orientation;const auto &v=msg.twist.twist.linear;const auto &w=msg.twist.twist.angular;
      const auto world=g1_navigation::planarVelocityInWorld({q.w,q.x,q.y,q.z},{v.x,v.y,v.z},{w.x,w.y,w.z});
      const double c=std::cos(next.pose.yaw),s=std::sin(next.pose.yaw);
      next.velocity={c*world.x()+s*world.y(),-s*world.x()+c*world.y(),world.z()};state_=next;
      odom_stamp_=stamp.nanoseconds();odom_received_=monotonicNow();odom_valid_=true;
    }catch(const std::exception &) {odom_valid_=false;publishZero("invalid_odometry_twist");}
  }
  void onPath(const plan_interfaces::msg::Se2Path &msg) {
    const rclcpp::Time stamp(msg.header.stamp);
    if(msg.header.frame_id!=world_||!freshStamp(stamp,path_timeout_)||stamp.nanoseconds()<path_stamp_) {
      controller_->invalidate();publishZero("invalid_path_stamp_or_frame");return;
    }
    if(have_plan_id_ && msg.plan_id<last_plan_id_) {
      controller_->invalidate();publishZero("decreasing_plan_id");return;
    }
    have_plan_id_=true;last_plan_id_=msg.plan_id;
    path_stamp_=stamp.nanoseconds();path_received_=monotonicNow();
    if(!msg.valid) {
      if(msg.reason=="new_goal"||msg.reason=="clock_reversed")controller_->resetGoal();
      else controller_->invalidate();
      publishZero("planner_"+msg.reason);return;
    }
    if(msg.poses.size()>20000){controller_->invalidate();publishZero("path_too_large");return;}
    g1_se2::Pose goal;std::vector<g1_se2::Pose> points;points.reserve(msg.poses.size());
    if(!decodePose(msg.goal,goal)){controller_->invalidate();publishZero("invalid_path_goal");return;}
    for(const auto &pose:msg.poses) {
      g1_se2::Pose p;if(!decodePose(pose,p)){controller_->invalidate();publishZero("invalid_path_pose");return;}
      points.push_back(p);
    }
    if(!controller_->setPath(msg.plan_id,points,goal))publishZero("invalid_path_geometry");
  }
  void tick() {
    const auto ros_now=now();const double steady=monotonicNow();
    if(last_ros_now_&&ros_now.nanoseconds()<last_ros_now_) {
      odom_valid_=false;map_valid_=false;odom_stamp_=0;map_stamp_=0;observation_stamp_=0;path_stamp_=0;have_plan_id_=false;
      dynamic_valid_=false;dynamic_stamp_=0;
      history_.clear();controller_->resetGoal();
      last_ros_now_=ros_now.nanoseconds();publishZero("clock_reversed");return;
    }
    last_ros_now_=ros_now.nanoseconds();
    if(!odom_valid_||steady-odom_received_>odom_timeout_||!freshStamp(rclcpp::Time(odom_stamp_,RCL_ROS_TIME),odom_timeout_)) {
      publishZero("stale_odometry");return;
    }
    if(!map_valid_||steady-map_received_>map_timeout_||!freshStamp(rclcpp::Time(map_stamp_,RCL_ROS_TIME),map_timeout_)) {
      publishZero("stale_map");return;
    }
    if(dynamic_enabled_) {
      if(!dynamic_valid_||steady-dynamic_received_>dynamic_timeout_||
         !freshStamp(rclcpp::Time(dynamic_stamp_,RCL_ROS_TIME),dynamic_timeout_)) {
        publishZero("stale_or_invalid_dynamic_scene");return;
      }
      dynamic_.age=std::max(0.0,(ros_now-rclcpp::Time(dynamic_stamp_,RCL_ROS_TIME)).seconds());
    }
    if(!controller_->hasPath()||steady-path_received_>path_timeout_||!freshStamp(rclcpp::Time(path_stamp_,RCL_ROS_TIME),path_timeout_)) {
      publishZero("stale_or_invalid_path");return;
    }
    // The odometry pose is sampled in ROS time. Predict its short remaining age
    // with measured twist; this is distinct from future command response delay.
    auto current=state_;
    current.pose=g1_se2::advance(current.pose,current.velocity.forward,current.velocity.lateral,current.velocity.yaw,
      std::max(0.0,(ros_now-rclcpp::Time(odom_stamp_,RCL_ROS_TIME)).seconds()));
    const auto result=controller_->solve(current,map_,steady,history_,&state_.pose,dynamic_enabled_?&dynamic_:nullptr);
    publish(result);
  }
  void publishZero(const std::string &reason) {g1_se2::ControlResult r;r.reason=reason;publish(r);}
  void publish(const g1_se2::ControlResult &result) {
    const auto stamp=now();const double steady=monotonicNow();
    const auto u=result.feasible?result.command:g1_se2::Command{};
    plan_interfaces::msg::CmdVelOri command;command.header.stamp=stamp;command.header.frame_id=body_;
    command.v_x=u.forward;command.v_y=0;command.v_yaw=u.yaw;
    command_pub_->publish(command);
    history_.push_back({steady,u});
    const double keep=controller_->config().delay+1;
    while(history_.size()>1 && history_[1].time<steady-keep)history_.erase(history_.begin());
    geometry_msgs::msg::TwistStamped velocity;velocity.header.stamp=stamp;velocity.header.frame_id=world_;
    velocity.twist.linear.x=std::cos(state_.pose.yaw)*u.forward;
    velocity.twist.linear.y=std::sin(state_.pose.yaw)*u.forward;velocity.twist.angular.z=u.yaw;velocity_pub_->publish(velocity);
    if(steady-last_status_>=0.1||result.reason!=last_reason_) {
      std::ostringstream text;text<<"{\"reason\":\""<<jsonEscape(result.reason)<<"\",\"feasible\":"<<(result.feasible?"true":"false")
        <<",\"terminal\":"<<(result.terminal?"true":"false")<<",\"mode\":\""
        <<(result.feasible?(result.terminal?"terminal":"tracking"):"stopped")<<"\",\"solve_ms\":"<<result.elapsed_ms
        <<",\"evaluations\":"<<result.evaluations<<",\"improvements\":"<<result.improvements
        <<",\"budget_exhausted\":"<<(result.budget_exhausted?"true":"false")<<",\"progress_m\":"<<result.progress
        <<",\"dynamic_enabled\":"<<(dynamic_enabled_?"true":"false")<<",\"dynamic_count\":"<<dynamic_.obstacles.size()
        <<",\"dynamic_age_s\":"<<(dynamic_stamp_?std::to_string(std::max(0.0,(stamp-rclcpp::Time(dynamic_stamp_,RCL_ROS_TIME)).seconds())):"null")
        <<",\"cost\":"<<(std::isfinite(result.cost)?std::to_string(result.cost):"null")<<"}";
      std_msgs::msg::String status;status.data=text.str();status_pub_->publish(status);last_status_=steady;last_reason_=result.reason;
      visualization_msgs::msg::Marker marker;marker.header.stamp=stamp;marker.header.frame_id=world_;
      marker.ns="se2_prediction";marker.id=0;marker.type=visualization_msgs::msg::Marker::LINE_STRIP;
      marker.action=result.feasible?visualization_msgs::msg::Marker::ADD:visualization_msgs::msg::Marker::DELETE;
      marker.pose.orientation.w=1;marker.scale.x=0.035;marker.color.g=0.8;marker.color.b=1;marker.color.a=1;
      for(const auto &p:result.prediction){geometry_msgs::msg::Point point;point.x=p.x;point.y=p.y;marker.points.push_back(point);}
      prediction_pub_->publish(marker);
      nav_msgs::msg::Path path;path.header=marker.header;
      for(const auto &p:result.prediction){geometry_msgs::msg::PoseStamped pose;pose.header=path.header;
        pose.pose.position.x=p.x;pose.pose.position.y=p.y;pose.pose.orientation.z=std::sin(p.yaw/2);
        pose.pose.orientation.w=std::cos(p.yaw/2);path.poses.push_back(pose);}
      path_prediction_pub_->publish(path);
    }
  }
  std::unique_ptr<g1_se2::ResponseController> controller_;g1_se2::DistanceGrid map_;g1_se2::State state_;
  g1_se2::DynamicScene dynamic_;bool dynamic_enabled_{true},dynamic_valid_{false};
  double dynamic_timeout_{0.5},dynamic_received_{0};std::int64_t dynamic_stamp_{0};
  std::vector<g1_se2::IssuedCommand> history_;std::string world_,body_,last_reason_;
  bool odom_valid_{false},map_valid_{false};double odom_timeout_,map_timeout_,path_timeout_;
  double odom_received_{0},map_received_{0},path_received_{0},last_status_{0};
  std::int64_t odom_stamp_{0},path_stamp_{0},last_ros_now_{0};
  std::int64_t map_stamp_{0};std::uint64_t map_revision_{0};
  std::int64_t observation_stamp_{0};std::uint64_t observation_revision_{0};double observation_received_{0};
  bool have_plan_id_{false};std::uint64_t last_plan_id_{0};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sdf_interfaces::msg::SdfMap>::SharedPtr map_sub_;
  rclcpp::Subscription<sdf_interfaces::msg::SdfObservation>::SharedPtr map_observation_sub_;
  rclcpp::Subscription<plan_interfaces::msg::Se2Path>::SharedPtr path_sub_;
  rclcpp::Subscription<plan_interfaces::msg::DynamicObstacleArray>::SharedPtr dynamic_sub_;
  rclcpp::Publisher<plan_interfaces::msg::CmdVelOri>::SharedPtr command_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr prediction_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_prediction_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<Se2MpcNode>());}catch(const std::exception &e){
    RCLCPP_FATAL(rclcpp::get_logger("se2_mpc_tracking"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}

