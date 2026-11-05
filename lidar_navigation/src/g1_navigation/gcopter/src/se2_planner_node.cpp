#include "gcopter/se2_planner.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <plan_interfaces/msg/se2_path.hpp>
#include <plan_interfaces/msg/dynamic_obstacle_array.hpp>
#include <sdf_interfaces/msg/sdf_map.hpp>
#include <sdf_interfaces/msg/sdf_observation.hpp>
#include <std_msgs/msg/string.hpp>
#include <future>
#include <memory>
#include <stdexcept>

namespace {
using Clock=std::chrono::steady_clock;
double age(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
bool decodePose(const geometry_msgs::msg::Pose &p,g1_se2::Pose &out) {
  const auto &q=p.orientation;
  const double n=std::hypot(std::hypot(q.x,q.y),std::hypot(q.z,q.w));
  if(!std::isfinite(n) || n<1e-8 || !std::isfinite(p.position.z)) return false;
  const double x=q.x/n,y=q.y/n,z=q.z/n,w=q.w/n;
  if(std::hypot(1-2*(y*y+z*z),2*(x*y+w*z))<1e-3) return false;
  out={p.position.x,p.position.y,std::atan2(2*(w*z+x*y),1-2*(y*y+z*z))};
  return g1_se2::finite(out);
}
geometry_msgs::msg::Pose encodePose(const g1_se2::Pose &p) {
  geometry_msgs::msg::Pose out;out.position.x=p.x;out.position.y=p.y;
  out.orientation.z=std::sin(p.yaw/2);out.orientation.w=std::cos(p.yaw/2);return out;
}
}

class Se2PlannerNode : public rclcpp::Node {
public:
  Se2PlannerNode():Node("se2_planner") {
    cfg_.minimum_speed=declare_parameter("controller.min_lin_vel",0.8);
    cfg_.maximum_speed=declare_parameter("encoder.forward_speed_mps",0.8);
    cfg_.maximum_yaw_rate=declare_parameter("encoder.yaw_speed_rad_s",0.8);
    cfg_.stop_radius=declare_parameter("controller.stop_threshold",0.4);
    cfg_.clearance=declare_parameter("gcopter.SafeDisMag",0.6);
    cfg_.primitive_length=declare_parameter("se2.primitive_length_m",0.35);
    cfg_.yaw_bins=declare_parameter("se2.yaw_bins",72);
    cfg_.curvature_samples=declare_parameter("se2.curvature_samples",5);
    cfg_.max_expansions=declare_parameter("se2.max_expansions",60000);
    cfg_.budget_ms=declare_parameter("se2.search_budget_ms",150.0);
    cfg_.turn_cost=declare_parameter("se2.turn_cost",0.15);
    const double inertia=declare_parameter("mpc.inertial_z",1.0);
    const double torque=declare_parameter("mpc.max_torque",0.6);
    if(!std::isfinite(inertia)||inertia<=0) throw std::invalid_argument("invalid yaw inertia");
    cfg_.maximum_yaw_acceleration=torque/inertia;
    cfg_.yaw_response_tau=declare_parameter("se2.response_tau_yaw_s",0.3);
    cfg_.maximum_yaw_command_rate=declare_parameter("se2.max_yaw_command_rate_rad_s2",0.6);
    deviation_=declare_parameter("se2.deviation_replan_m",0.35);
    hard_deviation_=declare_parameter("se2.max_path_error_m",1.3);
    yaw_deviation_=declare_parameter("se2.deviation_yaw_rad",0.5);
    odom_timeout_=declare_parameter("controller.odom_timeout_s",0.5);
    map_timeout_=declare_parameter("se2.map_timeout_s",1.0);
    progress_window_=declare_parameter("se2.progress_window_m",3.0);
    dynamic_enabled_=declare_parameter("dynamic.enabled",true);
    dynamic_timeout_=declare_parameter("dynamic.timeout_s",0.5);
    dynamic_horizon_=declare_parameter("dynamic.horizon_s",2.0);
    const double period=declare_parameter("se2.timer_period_s",0.1);
    for(double v:{deviation_,hard_deviation_,yaw_deviation_,odom_timeout_,map_timeout_,progress_window_,period,dynamic_timeout_,dynamic_horizon_})
      if(!std::isfinite(v) || v<=0) throw std::invalid_argument("invalid SE2 planner timing or distance parameter");
    if(!cfg_.valid()) throw std::invalid_argument("invalid SE2 planner search parameters");
    if(dynamic_horizon_>60)throw std::invalid_argument("dynamic horizon exceeds bounded time lattice");
    auto path_qos=rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    publisher_=create_publisher<plan_interfaces::msg::Se2Path>("/g1/se2_path",path_qos);
    status_=create_publisher<std_msgs::msg::String>("/g1/se2_planner/status",10);
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/Odometry_to_base_link",rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::SharedPtr m){
        g1_se2::Pose p;const rclcpp::Time stamp(m->header.stamp);
        const double dt=(now()-stamp).seconds();
        if(m->header.frame_id!="map" || m->child_frame_id!="g1_base_link" ||
           stamp.nanoseconds()<=0 || dt<-.05 || dt>odom_timeout_ || !decodePose(m->pose.pose,p)) {
          odom_valid_=false;invalidate("invalid_odometry");return;
        }
        if(odom_stamp_>0 && stamp.nanoseconds()<=odom_stamp_) return;
        const auto &q=m->pose.pose.orientation;const auto &v=m->twist.twist.angular;
        const double n2=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
        const double yaw_rate=(2*(q.x*q.z-q.w*q.y)*v.x+2*(q.y*q.z+q.w*q.x)*v.y+
                              (n2-2*(q.x*q.x+q.y*q.y))*v.z)/n2;
        if(!std::isfinite(yaw_rate)){odom_valid_=false;invalidate("invalid_angular_velocity");return;}
        pose_=p;yaw_rate_=yaw_rate;odom_stamp_=stamp.nanoseconds();odom_received_=Clock::now();odom_valid_=true;
      });
    map_sub_=create_subscription<sdf_interfaces::msg::SdfMap>("/sdf_map",path_qos,
      [this](sdf_interfaces::msg::SdfMap::SharedPtr m){
        const rclcpp::Time stamp(m->header.stamp);
        if(stamp.nanoseconds()>0) {
          // A transient full map can predate this process by hours. Its geometry
          // remains usable once a fresh matching observation confirms revision.
          if(m->header.frame_id!="map" || (now()-stamp).seconds()<-.05 ||
             (map_ && stamp.nanoseconds()<=map_geometry_stamp_))return;
        } else if(map_) return; // Legacy zero-stamp data can seed geometry only once.
        auto next=std::make_shared<g1_se2::DistanceGrid>();
        if(!next->assign(m->map_size.x,m->map_size.y,m->origin.x,m->origin.y,m->scale,m->sdf)) {
          map_.reset();map_lease_=false;invalidate("invalid_map");return;
        }
        map_=next;map_revision_=m->revision;map_geometry_stamp_=stamp.nanoseconds();
        map_stamp_=0;map_lease_=false;
        if(freshMapStamp(stamp))refreshMapLease(stamp.nanoseconds(),Clock::now());
        else if(stamp.nanoseconds()==0 && !dynamic_enabled_) {
          map_received_=Clock::now();map_lease_=true; // Explicit legacy static-only tests.
        }
        if(observation_revision_==map_revision_ && observation_stamp_>map_stamp_ &&
           freshMapStamp(rclcpp::Time(observation_stamp_,RCL_ROS_TIME)) && age(observation_received_)<=map_timeout_)
          refreshMapLease(observation_stamp_,observation_received_);
      });
    observation_sub_=create_subscription<sdf_interfaces::msg::SdfObservation>("/g1/sdf_observation",rclcpp::SensorDataQoS(),
      [this](sdf_interfaces::msg::SdfObservation::SharedPtr m){
        const rclcpp::Time stamp(m->header.stamp);
        // A future revision's observation cannot refresh the old grid. Keep the
        // old grid under its existing freshness lease until its full update arrives.
        if(m->header.frame_id!="map" || !freshMapStamp(stamp) || stamp.nanoseconds()<=observation_stamp_)return;
        observation_stamp_=stamp.nanoseconds();observation_revision_=m->revision;observation_received_=Clock::now();
        if(map_ && m->revision==map_revision_ && stamp.nanoseconds()>map_stamp_)
          refreshMapLease(stamp.nanoseconds(),observation_received_);
      });
    goal_sub_=create_subscription<geometry_msgs::msg::PoseStamped>("/g1/goal_pose",1,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr m){
        ++goal_version_;have_goal_=false;invalidate("new_goal");
        if(m->header.frame_id!="map" || !decodePose(m->pose,goal_)) {invalidate("invalid_goal");return;}
        // Preserve requested pose, including terminal yaw; search accepts a
        // position region and never overwrites the original request.
        original_goal_=m->pose;have_goal_=true;
      });
    dynamic_sub_=create_subscription<plan_interfaces::msg::DynamicObstacleArray>("/g1/dynamic_obstacles",rclcpp::SensorDataQoS(),
      [this](plan_interfaces::msg::DynamicObstacleArray::SharedPtr m){
        if(!dynamic_enabled_)return;
        const rclcpp::Time stamp(m->header.stamp);const double dt=(now()-stamp).seconds();
        if(!m->valid || m->header.frame_id!="map" || stamp.nanoseconds()<=0 || dt<-.05 || dt>dynamic_timeout_ ||
           m->obstacles.size()>128) {
          dynamic_valid_=false;invalidate("invalid_dynamic_obstacles");return;
        }
        if(dynamic_stamp_>0 && stamp.nanoseconds()<=dynamic_stamp_)return;
        g1_se2::DynamicScene scene;scene.horizon=dynamic_horizon_;scene.age=std::max(0.0,dt);
        for(const auto &o:m->obstacles) {
          if(!std::isfinite(o.center.z)||!std::isfinite(o.velocity.z)) {
            dynamic_valid_=false;invalidate("invalid_dynamic_geometry");return;
          }
          scene.obstacles.push_back({o.id,o.center.x,o.center.y,o.velocity.x,o.velocity.y,
            o.radius,o.uncertainty_radius,o.velocity_uncertainty});
        }
        if(!scene.valid()){dynamic_valid_=false;invalidate("invalid_dynamic_geometry");return;}
        dynamic_scene_=std::move(scene);dynamic_stamp_=stamp.nanoseconds();dynamic_received_=Clock::now();dynamic_valid_=true;
        tick(); // One bounded activity check; search remains in the single worker.
      });
    timer_=create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(period)),
                            [this]{tick();});
  }
private:
  void refreshMapLease(int64_t stamp,Clock::time_point received) {
    map_stamp_=stamp;map_received_=received;map_lease_=true;
  }
  bool freshMapStamp(const rclcpp::Time &stamp) const {
    const double dt=(now()-stamp).seconds();
    return stamp.nanoseconds()>0 && dt>=-.05 && dt<=map_timeout_;
  }
  void publish() {
    plan_interfaces::msg::Se2Path m;m.header.frame_id="map";m.header.stamp=now();
    m.plan_id=plan_id_;m.valid=active_;m.reason=reason_;m.goal=original_goal_;
    if(active_) {m.poses.reserve(path_.size());for(const auto &p:path_)m.poses.push_back(encodePose(p));}
    publisher_->publish(m);
    std_msgs::msg::String s;s.data=reason_;status_->publish(s);
  }
  void invalidate(const std::string &why) {
    if(active_ || reason_!=why) ++plan_id_;
    active_=false;path_.clear();progress_=0;reason_=why;publish();
  }
  bool inputsFresh() const {
    const bool source_fresh=map_stamp_>0?freshMapStamp(rclcpp::Time(map_stamp_,RCL_ROS_TIME)):!dynamic_enabled_;
    return odom_valid_ && map_ && map_lease_ && source_fresh && age(odom_received_)<=odom_timeout_ && age(map_received_)<=map_timeout_;
  }
  void tick() {
    const auto ros_now=now().nanoseconds();
    if(last_ros_now_ && ros_now<last_ros_now_) {
      ++goal_version_;have_goal_=false;odom_valid_=false;odom_stamp_=0;map_.reset();
      map_stamp_=0;map_geometry_stamp_=0;map_revision_=0;map_lease_=false;
      observation_stamp_=0;observation_revision_=0;
      dynamic_valid_=false;dynamic_stamp_=0;invalidate("clock_reversed");
    }
    last_ros_now_=ros_now;
    if(!have_goal_) {if(active_)invalidate("no_goal");return;}
    if(!inputsFresh() || ros_now-odom_stamp_>static_cast<int64_t>(odom_timeout_*1e9) || ros_now<odom_stamp_) {
      invalidate("stale_odometry_or_map");return;
    }
    auto scene=dynamic_scene_;scene.age=std::max(0.0,(ros_now-dynamic_stamp_)*1e-9);scene.horizon=dynamic_horizon_;
    if(dynamic_enabled_ && (!dynamic_valid_ || age(dynamic_received_)>dynamic_timeout_ ||
        scene.age>dynamic_timeout_ || ros_now<dynamic_stamp_-50000000)) {
      invalidate("stale_dynamic_obstacles");return;
    }
    if(dynamic_enabled_ && !scene.safe(pose_,0,cfg_.clearance)) {invalidate("dynamic_current_collision");return;}
    auto dynamicSafe=[&](const std::vector<g1_se2::Pose> &path,std::size_t progress){
      return !dynamic_enabled_ || g1_se2::remainingDynamicSafe(scene,path,progress,pose_,cfg_.minimum_speed,
        cfg_.clearance,cfg_.maximum_yaw_rate);
    };
    if(active_) {
      progress_=g1_se2::forwardProgress(path_,pose_,progress_,progress_window_);
      const double error=g1_se2::distance(path_[progress_],pose_);
      if(error>hard_deviation_) invalidate("path_deviation_hard_limit");
      else if(!g1_se2::remainingSafe(*map_,path_,progress_,cfg_.clearance) ||
              !map_->safe(pose_,cfg_.clearance)) invalidate("path_collision");
      else if(dynamicSafe(path_,progress_) && error<=deviation_ && (g1_se2::distance(pose_,goal_)<=cfg_.stop_radius ||
              std::abs(g1_se2::wrap(path_[progress_].yaw-pose_.yaw))<=yaw_deviation_)) {publish();return;}
      else reason_="tracking_pending_replan"; // Keep a safe path until atomic candidate replacement.
    }
    if(pending_.valid()) {
      if(pending_.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {publish();return;}
      auto candidate=pending_.get();
      if(search_version_==goal_version_ && candidate.valid) {
        const auto nearest=g1_se2::forwardProgress(candidate.poses,pose_,0,progress_window_);
        if(g1_se2::distance(candidate.poses[nearest],pose_)<=deviation_ &&
           (g1_se2::distance(pose_,goal_)<=cfg_.stop_radius ||
            std::abs(g1_se2::wrap(candidate.poses[nearest].yaw-pose_.yaw))<=yaw_deviation_) &&
           g1_se2::remainingSafe(*map_,candidate.poses,nearest,cfg_.clearance) && map_->safe(pose_,cfg_.clearance) &&
           dynamicSafe(candidate.poses,nearest)) {
          path_=std::move(candidate.poses);progress_=nearest;active_=true;++plan_id_;reason_="tracking";publish();return;
        }
        if(!active_) invalidate("candidate_no_longer_valid");
      } else if(search_version_==goal_version_ && !active_) {invalidate(candidate.reason);}
    }
    // One immutable map snapshot and one bounded search worker. Sensor callbacks
    // and stale-input invalidation remain responsive while a difficult goal searches.
    const auto map=map_;const auto start=pose_,goal=goal_;const auto cfg=cfg_;const double rate=yaw_rate_;
    const bool use_dynamic=dynamic_enabled_;
    search_version_=goal_version_;
    pending_=std::async(std::launch::async,[map,start,goal,cfg,rate,scene,use_dynamic]{
      return g1_se2::searchForward(*map,start,goal,cfg,rate,use_dynamic?&scene:nullptr);});
    publish();
  }
  g1_se2::SearchConfig cfg_;g1_se2::Pose pose_,goal_;
  std::shared_ptr<const g1_se2::DistanceGrid> map_;
  g1_se2::DynamicScene dynamic_scene_;
  geometry_msgs::msg::Pose original_goal_;
  std::vector<g1_se2::Pose> path_;std::size_t progress_{0};
  std::future<g1_se2::SearchResult> pending_;
  Clock::time_point odom_received_,map_received_,dynamic_received_,observation_received_;
  int64_t odom_stamp_{0},last_ros_now_{0},dynamic_stamp_{0},map_stamp_{0},map_geometry_stamp_{0},observation_stamp_{0};
  uint64_t goal_version_{0},search_version_{0},plan_id_{0},map_revision_{0},observation_revision_{0};
  bool odom_valid_{false},have_goal_{false},active_{false},map_lease_{false};
  bool dynamic_enabled_{true},dynamic_valid_{false};double dynamic_timeout_,dynamic_horizon_;
  double deviation_,hard_deviation_,yaw_deviation_,odom_timeout_,map_timeout_,progress_window_,yaw_rate_{0};
  std::string reason_{"waiting_for_goal"};
  rclcpp::Publisher<plan_interfaces::msg::Se2Path>::SharedPtr publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sdf_interfaces::msg::SdfMap>::SharedPtr map_sub_;
  rclcpp::Subscription<sdf_interfaces::msg::SdfObservation>::SharedPtr observation_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<plan_interfaces::msg::DynamicObstacleArray>::SharedPtr dynamic_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Se2PlannerNode>());rclcpp::shutdown();return 0;
}
