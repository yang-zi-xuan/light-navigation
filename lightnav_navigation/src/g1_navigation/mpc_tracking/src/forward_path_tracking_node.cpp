#include "mpc_tracking/measured_motion.hpp"

#include <nav_msgs/msg/odometry.hpp>
#include <plan_interfaces/msg/body_tracking_sample.hpp>
#include <plan_interfaces/msg/cmd_vel_ori.hpp>
#include <plan_interfaces/msg/light_nav_trajectory.hpp>
#include <plan_interfaces/navigation_identity.hpp>
#include <plan_interfaces/srv/cancel_light_nav_tracking.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <charconv>
#include <cstdlib>
#include <deque>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>

class ForwardPathNode : public rclcpp::Node {
public:
  explicit ForwardPathNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node("forward_path_tracking", options) {
    localization_revision_ns_=revisionTime();
    preview_ = declare_parameter<bool>("preview", false);
    if (!preview_)
      commands_ = create_publisher<plan_interfaces::msg::CmdVelOri>("/g1/cmd_vel_ori", 10);
    status_ = create_publisher<std_msgs::msg::String>(
        preview_ ? "/lightnav/preview/status" : "/g1/controller/status", 10);
    paths_ = create_subscription<Path>(preview_ ? "/lightnav/preview/trajectory" : "/lightnav/trajectory", 10,
        [this](Path::ConstSharedPtr msg) { queuePath(std::move(msg)); });
    odometry_source_ = declare_parameter<std::string>("odometry_source", "lidar");
    if (odometry_source_ == "lidar") {
      odometry_ = create_subscription<nav_msgs::msg::Odometry>("/Odometry_to_base_link", rclcpp::SensorDataQoS(),
          [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { onOdom(*msg); });
      localization_ = create_subscription<std_msgs::msg::String>("/g1/localization/status", 5,
          [this](std_msgs::msg::String::ConstSharedPtr msg) { onLocalization(msg->data); });
    } else if (odometry_source_ == "body") {
      body_odometry_ = create_subscription<BodySample>("/g1/body_odom/tracking", rclcpp::SensorDataQoS(),
          [this](BodySample::ConstSharedPtr msg) { onBodyOdometry(*msg); });
    } else {
      throw std::invalid_argument("odometry_source must be lidar or body");
    }
    cancel_ = create_service<Cancel>(preview_ ? "/lightnav/preview/cancel" : "/g1/navigation/lightnav_cancel",
        [this](const std::shared_ptr<Cancel::Request> req, std::shared_ptr<Cancel::Response> resp) {
          cancelPath(*req,*resp);
        });
    timer_=create_wall_timer(std::chrono::milliseconds(100),[this] { tick(); });
  }

private:
  friend struct ForwardNodeTestPeer;
  using Path=plan_interfaces::msg::LightNavTrajectory;
  using BodySample=plan_interfaces::msg::BodyTrackingSample;
  using Cancel=plan_interfaces::srv::CancelLightNavTracking;
  using Pose=g1_forward::Pose;
  using Clock=std::chrono::steady_clock;
  static std::uint64_t revisionTime() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        Clock::now().time_since_epoch()).count();
  }
  struct OdomSample { std::int64_t stamp; Pose pose; g1_forward::BodyTwist twist; };
  struct Identity { std::string session,goal; std::uint64_t generation{}, seq{}; };
  static bool validId(const std::string &value) {
    if (value.empty() || value.size()>128) return false;
    return std::all_of(value.begin(),value.end(),[](unsigned char ch) {
      return ch>31 && ch<127;
    });
  }
  static void jsonPose(std::ostream &os,Pose p) { os<<"["<<p.x<<","<<p.y<<","<<p.yaw<<"]"; }
  static std::size_t field(const std::string &record,const char *name) {
    const auto key=record.find(std::string("\"")+name+"\"");
    if (key==std::string::npos) return key;
    const auto colon=record.find(':',key+std::char_traits<char>::length(name)+2);
    return colon==std::string::npos?colon:record.find_first_not_of(" \n\r\t",colon+1);
  }
  void onLocalization(const std::string &record) {
    const auto epoch_pos=field(record,"epoch_ns"),stamp_pos=field(record,"stamp_s"),valid_pos=field(record,"tracking");
    if(epoch_pos==record.npos || stamp_pos==record.npos || valid_pos==record.npos) return;
    std::int64_t epoch=0;
    const auto parsed=std::from_chars(record.data()+epoch_pos,record.data()+record.size(),epoch);
    if(parsed.ec!=std::errc() || epoch<=0 || !acceptEpoch(epoch)) return;
    if(record.compare(valid_pos,4,"true")!=0) return;
    char *end=nullptr;
    const double seconds=std::strtod(record.c_str()+stamp_pos,&end);
    if(end==record.c_str()+stamp_pos || !std::isfinite(seconds) || seconds<=0 || seconds>2147483647) return;
    const auto ns=static_cast<std::int64_t>(std::llround(seconds*1e9));
    confirmed_stamps_.push_back(ns);
    if(confirmed_stamps_.size()>32) confirmed_stamps_.pop_front();
    matchOdometry();
  }
  void clearOdometry() {
    history_.clear(); motion_.clear(); unconfirmed_.clear(); confirmed_stamps_.clear();
  }
  bool acceptEpoch(std::uint64_t epoch) {
    if (!epoch || epoch < localization_epoch_) return false;
    const bool changed = localization_epoch_ && epoch != localization_epoch_;
    localization_epoch_ = epoch;
    if (changed) {
      clearOdometry();
      invalidate("localization_reset");
    }
    return true;
  }
  void loseOdometry(const char* reason) {
    const bool had_state = history_.latest() || tracker_.hasPath() || pending_;
    clearOdometry();
    if (had_state) invalidate(reason);
  }
  bool acceptSample(const OdomSample& sample) {
    const auto previous_stamp = history_.lastStamp();
    const Pose previous = previous_stamp ? history_.latest()->pose : Pose{};
    const auto update = history_.push(sample.stamp, sample.pose);
    if (update == g1_forward::OdomHistory::Update::Discarded) return false;
    const bool reset = update == g1_forward::OdomHistory::Update::Reset;
    motion_.update(reset ? 0 : previous_stamp, previous, sample.stamp, sample.pose, sample.twist);
    if (reset) {
      unconfirmed_.clear();
      confirmed_stamps_.clear();
      invalidate("localization_reset");
    }
    return reset;
  }
  void matchOdometry() {
    // The LIO publishes pose and health separately on DDS. Pair using its
    // scan timestamp before admitting a pose to the current map epoch.
    for(auto p=unconfirmed_.begin(); p!=unconfirmed_.end();) {
      const auto match=std::find_if(confirmed_stamps_.begin(),confirmed_stamps_.end(),[&](std::int64_t s) {
        return std::abs(s-p->stamp)<=2000;  // double seconds to ROS nanoseconds rounding
      });
      if(match==confirmed_stamps_.end()) {++p;continue;}
      const auto sample=*p;
      confirmed_stamps_.erase(match);
      p=unconfirmed_.erase(p);
      if (acceptSample(sample)) return;
    }
  }
  void onOdom(const nav_msgs::msg::Odometry &msg) {
    if (msg.header.frame_id!="map" || msg.child_frame_id!="g1_base_link") {
      loseOdometry("localization_reset");
      return;
    }
    auto sample = planarSample(msg.header, msg.pose.pose, msg.twist.twist);
    if (!sample) return;
    unconfirmed_.push_back(*sample);
    if(unconfirmed_.size()>32) unconfirmed_.pop_front();
    matchOdometry();
  }
  static std::optional<OdomSample> planarSample(const std_msgs::msg::Header& header,
      const geometry_msgs::msg::Pose& pose, const geometry_msgs::msg::Twist& twist) {
    const auto& q = pose.orientation;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (!std::isfinite(norm) || norm < 1e-9 || header.stamp.sec < 0 ||
        header.stamp.nanosec >= 1000000000u) return {};
    const double yaw = std::atan2(2.0*(q.w*q.z+q.x*q.y), norm-2.0*(q.y*q.y+q.z*q.z));
    return OdomSample{rclcpp::Time(header.stamp).nanoseconds(), {pose.position.x, pose.position.y, yaw},
                      {twist.linear.x, twist.linear.y, twist.angular.z}};
  }
  void onBodyOdometry(const BodySample& msg) {
    if (msg.epoch_ns > localization_epoch_) last_body_stamp_ = 0;
    if (!acceptEpoch(msg.epoch_ns)) return;
    if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000u) {
      loseOdometry("localization_lost");
      return;
    }
    const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    if (stamp < last_body_stamp_) return;
    last_body_stamp_ = stamp;
    if (!msg.valid || msg.header.frame_id != "body_odom") {
      loseOdometry("localization_lost");
      return;
    }
    const auto sample = planarSample(msg.header, msg.pose, msg.twist);
    if (sample && g1_forward::finite(sample->pose)) acceptSample(*sample);
    else loseOdometry("localization_lost");
  }
  void resetPath(const std::string &reason) {
    tracker_.clear();
    output_={};
    reason_=reason;
  }
  void cancelPath(const Cancel::Request &req,Cancel::Response &resp) {
    if (!validId(req.session_id)) { resp.reason="invalid_session"; return; }
    if (req.expected_localization_revision_ns || req.observation_capture_stamp_ns) {
      if (req.expected_localization_revision_ns!=localization_revision_ns_ ||
          req.observation_capture_stamp_ns>static_cast<std::uint64_t>(INT64_MAX) ||
          !localizationReady() || !history_.at(static_cast<std::int64_t>(req.observation_capture_stamp_ns))) {
        resp.reason="localization_changed";
        return;
      }
    }
    auto &fence=cancelled_[req.session_id];
    fence=std::max(fence,req.through_generation);
    if (pending_ && pending_->navigation_session==req.session_id &&
        pending_->navigation_generation<=fence) pending_.reset();
    if (tracker_.hasPath() && id_.session!=req.session_id) {
      resp.reason="different_session_active";
      return;
    }
    if (id_.session==req.session_id && id_.generation<=fence) {
      resetPath("lightnav_cancelled");
      publishCommand();
      publishStatus();
    }
    resp.stopped=true;
    resp.reason="generations_cancelled";
  }
  void invalidate(const std::string &reason) {
    localization_revision_ns_=std::max(localization_revision_ns_+1, revisionTime());
    resetPath(reason);
    trajectory_.clear();
    entry_progress_.reset();
    previous_.reset();
    publishCommand();
    if (pending_) {
      rejected(*pending_,reason.c_str());
      pending_.reset();
    }
    publishStatus();
  }
  bool localizationReady() {
    return history_.lastStamp()>history_.firstStamp() && history_.fresh(now().nanoseconds());
  }
  void rejected(const Path &msg,const char *reason) {
    // A rejected replacement leaves the live reference intact. Emit an identifiable diagnostic for the sender.
    std::ostringstream os;
    os<<"{\"session_id\":"<<std::quoted(msg.navigation_session)<<",\"request_id\":"<<std::quoted(msg.goal_id)
      <<",\"generation\":"<<msg.navigation_generation<<",\"sequence\":"<<msg.inference_sequence
      <<",\"localization_revision_ns\":"<<msg.localization_revision_ns
      <<",\"odometry_source\":"<<std::quoted(odometry_source_)
      <<",\"reason\":"<<std::quoted(reason)<<",\"accepted\":false,\"preview\":"<<(preview_?"true":"false")
      <<",\"active_generation\":"<<id_.generation<<"}";
    std_msgs::msg::String status;
    status.data=os.str();
    status_->publish(status);
  }
  bool validPath(const Path &msg) {
    if (!validId(msg.navigation_session) || !validId(msg.goal_id)) return false;
    const auto fence=cancelled_.find(msg.navigation_session);
    if (fence!=cancelled_.end() && msg.navigation_generation<=fence->second) {
      rejected(msg,"task_fenced"); return false;
    }
    if (msg.localization_revision_ns!=localization_revision_ns_) {
      rejected(msg,"localization_changed"); return false;
    }
    if (msg.header.frame_id!="g1_base_link" || !msg.observation_capture_stamp_ns ||
        msg.observation_capture_stamp_ns>static_cast<std::uint64_t>(INT64_MAX)) {
      rejected(msg,"invalid_capture"); return false;
    }
    auto gate=gate_;
    const auto now_ns=now().nanoseconds();
    if (!gate.accept(msg.navigation_session,msg.navigation_generation,msg.header.stamp.sec,
                     msg.header.stamp.nanosec,now_ns) ||
        (msg.navigation_session==id_.session && msg.goal_id==id_.goal && msg.inference_sequence<=id_.seq)) {
      rejected(msg,"out_of_order_trajectory"); return false;
    }
    const bool valid=msg.waypoints.size()==10 && std::isfinite(msg.waypoint_dt_s) && msg.waypoint_dt_s>0 &&
        std::all_of(msg.waypoints.begin(),msg.waypoints.end(),[](const auto &p) {
          return g1_forward::finite({p.x,p.y,p.theta});
        });
    if (!valid) rejected(msg,"invalid_waypoints");
    return valid;
  }
  void queuePath(Path::ConstSharedPtr msg) {
    if (!validPath(*msg)) return;
    if (pending_) {
      const bool same_session=pending_->navigation_session==msg->navigation_session;
      const bool out_of_order=same_session
          ? msg->navigation_generation<=pending_->navigation_generation
          : rclcpp::Time(msg->header.stamp)<=rclcpp::Time(pending_->header.stamp);
      if (out_of_order) {rejected(*msg,"out_of_order_trajectory");return;}
      rejected(*pending_,"superseded_before_control_tick");
    }
    pending_=std::move(msg);
  }
  void applyPending() {
    if (!pending_) return;
    auto next=std::move(pending_);
    const auto &msg=*next;
    if (!validPath(msg)) return;
    const auto now_ns=now().nanoseconds();
    if (!localizationReady()) {rejected(msg,"localization_unavailable");return;}
    const auto pose=history_.at(static_cast<std::int64_t>(msg.observation_capture_stamp_ns));
    if (!pose) {rejected(msg,"capture_pose_unavailable");return;}
    std::vector<Pose> relative;
    relative.reserve(msg.waypoints.size());
    for (const auto &wp:msg.waypoints) relative.push_back({wp.x,wp.y,wp.theta});
    const bool replacing=tracker_.hasPath();
    const double frame_age_s=std::max(0.0,(now_ns-static_cast<std::int64_t>(msg.observation_capture_stamp_ns))*1e-9);
    const bool consecutive=id_.session==msg.navigation_session && id_.goal==msg.goal_id &&
        id_.seq+1==msg.inference_sequence && switched_at_>0 && now_ns>switched_at_;
    const double interval_s=consecutive ? (now_ns-switched_at_)*1e-9 : frame_age_s;
    if (!tracker_.setPath(relative,*pose,msg.waypoint_dt_s,frame_age_s+interval_s)) {
      rejected(msg,"invalid_waypoints");return;
    }
    trajectory_=tracker_.path();
    previous_=replacing ? std::optional<Identity>(id_) : std::nullopt;
    id_={msg.navigation_session,msg.goal_id,msg.navigation_generation,msg.inference_sequence};
    gate_.accept(msg.navigation_session,msg.navigation_generation,msg.header.stamp.sec,
                 msg.header.stamp.nanosec,now_ns);
    capture_=*pose;
    switch_pose_=history_.latest()->pose;
    capture_stamp_=msg.observation_capture_stamp_ns;
    switched_at_=now_ns;
    entry_progress_.reset();
    reason_=replacing?"trajectory_replaced":"trajectory_accepted";
  }
  void tick() {
    const auto instant=Clock::now();
    const double dt=std::chrono::duration<double>(instant-last_tick_).count();
    last_tick_=instant;
    if (history_.latest() && !history_.fresh(now().nanoseconds())) {
      clearOdometry();
      invalidate("localization_lost");
      return;
    }
    applyPending();
    if (tracker_.hasPath()) {
      output_=tracker_.step(history_.latest()->pose,dt,motion_.value());
      if (!entry_progress_) entry_progress_=output_.progress;
      if (output_.finished) {
        if (id_.generation!=last_computed_generation_ || id_.session!=last_computed_session_) publishStatus();
        reason_="trajectory_exhausted";
      }
      last_computed_session_=id_.session;
      last_computed_generation_=id_.generation;
    }
    publishCommand();
    publishStatus();
  }
  void publishCommand() {
    if (!commands_) return;
    plan_interfaces::msg::CmdVelOri cmd;
    cmd.header.stamp=now();cmd.header.frame_id="g1_base_link";
    cmd.v_x=output_.vx;cmd.v_y=output_.vy;cmd.v_yaw=output_.yaw_rate;
    cmd.ori_yaw=output_.steering_yaw;cmd.map_session_id=id_.session;
    cmd.goal_id=id_.goal;cmd.generation=id_.generation;
    commands_->publish(cmd);
  }
  void publishStatus() {
    const bool active=tracker_.hasPath();
    std::ostringstream os;
    os<<std::setprecision(12)<<"{\"session_id\":"<<std::quoted(id_.session)
      <<",\"request_id\":"<<std::quoted(id_.goal)<<",\"generation\":"<<id_.generation
      <<",\"sequence\":"<<id_.seq<<",\"replaced_sequence\":";
    if(previous_) os<<previous_->seq;else os<<"null";
    os<<",\"replaced_generation\":";
    if(previous_) os<<previous_->generation;else os<<"null";
    os<<",\"replaced_request_id\":";
    if(previous_) os<<std::quoted(previous_->goal);else os<<"null";
    os<<",\"preview\":"<<(preview_?"true":"false")<<",\"accepted\":true"
      <<",\"has_goal\":"<<(active?"true":"false")<<",\"has_path\":"<<(active?"true":"false")
      <<",\"mode\":"<<std::quoted(active?"tracking":"stopped")<<",\"phase\":"<<std::quoted(output_.phase)
      <<",\"reason\":"<<std::quoted(reason_)<<",\"capture_stamp_ns\":"<<capture_stamp_
      <<",\"odom_history_start_ns\":"<<history_.firstStamp()<<",\"odom_history_end_ns\":"<<history_.lastStamp()
      <<",\"localization_epoch_ns\":"<<localization_epoch_
      <<",\"odometry_source\":"<<std::quoted(odometry_source_)
      <<",\"localization_revision_ns\":"<<localization_revision_ns_
      <<",\"localization_ready\":"<<(localizationReady()?"true":"false")
      <<",\"switched_at_ns\":"<<switched_at_<<",\"capture_pose\":";
    jsonPose(os,capture_);
    os<<",\"current_pose\":";
    if (history_.latest()) jsonPose(os,history_.latest()->pose);else os<<"null";
    os<<",\"switch_pose\":";jsonPose(os,switch_pose_);
    os<<",\"world_waypoints\":[";
    const auto &path=trajectory_;
    for (std::size_t i=1;i<path.size();++i) {if(i>1)os<<",";jsonPose(os,path[i]);}
    os<<"],\"target_pose\":";jsonPose(os,output_.target);
    os<<",\"entry_progress_index\":";
    if (entry_progress_) os<<*entry_progress_; else os<<"null";
    const auto &measured=motion_.value();
    os<<",\"measured_vx_m_s\":"; if (measured) os<<measured->vx; else os<<"null";
    os<<",\"measured_vy_m_s\":"; if (measured) os<<measured->vy; else os<<"null";
    os<<",\"measured_yaw_rad_s\":"; if (measured) os<<measured->yaw_rate; else os<<"null";
    os<<",\"progress_index\":"<<output_.progress<<",\"cross_track_m\":"<<output_.cross_track
      <<",\"heading_error_rad\":"<<output_.heading_error<<",\"steering_yaw_rad\":"<<output_.steering_yaw
      <<",\"lateral_intent\":"<<output_.lateral_intent<<",\"command_vx_m_s\":"<<output_.vx
      <<",\"command_vy_m_s\":"<<output_.vy<<",\"command_yaw_rad_s\":"<<output_.yaw_rate
      <<",\"course_speed_limit_m_s\":"<<output_.course_speed_limit
      <<",\"speed_limit_m_s\":"<<g1_forward::kPlanarSpeed<<"}";
    std_msgs::msg::String status;status.data=os.str();status_->publish(status);
  }

  bool preview_{};
  g1_forward::Tracker tracker_;
  g1_forward::OdomHistory history_;
  g1_forward::MotionEstimate motion_;
  std::optional<double> entry_progress_;
  std::string odometry_source_;
  std::int64_t last_body_stamp_{};
  std::uint64_t localization_epoch_{};
  std::uint64_t localization_revision_ns_{};
  std::deque<OdomSample> unconfirmed_;
  std::deque<std::int64_t> confirmed_stamps_;
  g1_forward::Output output_;
  Pose capture_{},switch_pose_{};
  std::vector<Pose> trajectory_;
  std::string last_computed_session_;
  std::uint64_t last_computed_generation_{};
  std::uint64_t capture_stamp_{};
  std::int64_t switched_at_{};
  Clock::time_point last_tick_{Clock::now()};
  Identity id_;
  std::optional<Identity> previous_;
  Path::ConstSharedPtr pending_;
  plan_interfaces::NavigationIdentityGate gate_;
  std::unordered_map<std::string,std::uint64_t> cancelled_;
  std::string reason_{"waiting_for_trajectory"};
  rclcpp::Publisher<plan_interfaces::msg::CmdVelOri>::SharedPtr commands_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<Path>::SharedPtr paths_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<BodySample>::SharedPtr body_odometry_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr localization_;
  rclcpp::Service<Cancel>::SharedPtr cancel_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#ifndef G1_FORWARD_NODE_TEST
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<ForwardPathNode>());
  rclcpp::shutdown();
  return 0;
}
#endif
