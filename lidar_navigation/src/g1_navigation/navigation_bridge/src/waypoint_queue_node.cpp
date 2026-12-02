#include "navigation_bridge/waypoint_queue.hpp"
#include "navigation_bridge/queue_store.hpp"
#include "navigation_bridge/codex_queue_adapter.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <plan_interfaces/msg/navigation_goal.hpp>
#include <plan_interfaces/msg/navigation_progress.hpp>
#include <plan_interfaces/msg/navigation_queue_state.hpp>
#include <plan_interfaces/srv/manage_waypoint_queue.hpp>
#include <plan_interfaces/srv/preview_navigation_segment.hpp>
#include <point_lio_enhance/msg/lio_info.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <random>
#include <sstream>

namespace wp = navigation_bridge::waypoints;
using Goal = plan_interfaces::msg::NavigationGoal;
using State = plan_interfaces::msg::NavigationQueueState;
using Waypoint = plan_interfaces::msg::NavigationWaypoint;
using Manage = plan_interfaces::srv::ManageWaypointQueue;
using Preview = plan_interfaces::srv::PreviewNavigationSegment;
using LioInfo = point_lio_enhance::msg::LioInfo;

class WaypointQueueNode : public rclcpp::Node {
public:
  WaypointQueueNode() : Node("waypoint_queue") {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description="Fixed world frame for queue poses; startup only.";
    frame_=declare_parameter("queue.world_frame",std::string("map"),d);
    d.description="Maximum direct PoseStamped source age in ROS seconds; finite positive, startup only.";
    direct_age_=declare_parameter("queue.direct_goal_max_age_s",5.0,d);
    d.description="Enable advisory adjacent-segment JPS previews; one outstanding request, at most 1 Hz.";
    previews_enabled_=declare_parameter("queue.preview_enabled",true,d);
    d.description="Persisted queue file; empty disables. Only a fresh file left by an automatic restart is restored.";
    store_path_=declare_parameter("queue.store_path",std::string(""),d);
    d.description="Maximum age of a persisted queue that may still be restored, wall-clock seconds.";
    restore_max_age_s_=declare_parameter("queue.restore_max_age_s",30.0,d);
    d.description="Minimum interval between pose-driven persistence writes, seconds; edits persist immediately.";
    persist_period_s_=declare_parameter("queue.persist_period_s",0.2,d);
    d.description="Consecutive poses implying a higher speed are not trusted for relative offsets, m/s.";
    max_speed_=declare_parameter("queue.max_plausible_speed_m_s",1.5,d);
    d.description="Odometry child frame expected for robot poses.";
    body_frame_=declare_parameter("queue.body_frame",std::string("g1_base_link"),d);
    if(frame_.empty()||!std::isfinite(direct_age_)||direct_age_<=0||direct_age_>60||
       !std::isfinite(restore_max_age_s_)||restore_max_age_s_<0||!std::isfinite(persist_period_s_)||persist_period_s_<0||
       !std::isfinite(max_speed_)||max_speed_<=0||body_frame_.empty())
      throw std::invalid_argument("invalid queue parameters");
    std::ostringstream id;
    id<<std::hex<<std::chrono::steady_clock::now().time_since_epoch().count()<<'-'<<std::random_device{}();
    session_=id.str();
    // Read the previous generation's file before anything can overwrite it.
    loadStore();
    goal_pub_=create_publisher<Goal>("/g1/navigation/active_goal",rclcpp::QoS(1).reliable().transient_local());
    state_pub_=create_publisher<State>("/g1/navigation/queue_state",rclcpp::QoS(1).reliable().transient_local());
    service_=create_service<Manage>("/g1/navigation/queue",[this](const std::shared_ptr<Manage::Request> req,std::shared_ptr<Manage::Response> res){
      const auto before=queue_.revision();
      wp::Item item;std::string reason;bool accepted=false;
      if(codex_adapter_&&!codex_adapter_->acceptsGoals()&&
         req->operation!=Manage::Request::REMOVE_IDS&&req->operation!=Manage::Request::CLEAR_ALL) {
        res->accepted=false;res->reason=codex_adapter_->stationarySonic()?"sonic_stationary_only":"manual_or_operator_pause";
        res->state=state();return;
      }
      switch(req->operation) {
        case Manage::Request::ADD_INTERMEDIATE:
          accepted=decode(req->waypoint,item,reason)&&queue_.add(item,reason);break;
        case Manage::Request::SET_FINAL:
          accepted=decode(req->waypoint,item,reason)&&queue_.setFinal(item,reason,req->clear_intermediates);break;
        case Manage::Request::APPEND_FINAL:
          accepted=decode(req->waypoint,item,reason)&&queue_.appendFinal(item,reason);break;
        case Manage::Request::REMOVE_IDS: accepted=queue_.remove(req->ids,reason);break;
        case Manage::Request::CLEAR_ALL: clearQueue();reason="cleared";accepted=true;break;
        default: reason="unknown_operation";break;
      }
      if(accepted&&req->operation==Manage::Request::SET_FINAL&&codex_adapter_)
        codex_adapter_->noteExternalReplacement({item.id});
      if(accepted&&before!=queue_.revision()) changed(reason);
      res->accepted=accepted;res->reason=reason;res->state=state();
    });
    direct_=create_subscription<geometry_msgs::msg::PoseStamped>("/g1/goal_pose",10,[this](geometry_msgs::msg::PoseStamped::ConstSharedPtr p){
      if(codex_adapter_&&!codex_adapter_->acceptsGoals())return;
      if(p->header.stamp.sec<0||p->header.stamp.nanosec>=1000000000U) {
        reason_="invalid_direct_goal_stamp";state_pub_->publish(state());return;
      }
      const double age=(now()-rclcpp::Time(p->header.stamp)).seconds();
      Waypoint point;point.id="direct";point.pose=*p;wp::Item item;std::string reason;
      if(rclcpp::Time(p->header.stamp).nanoseconds()<=direct_stamp_floor_||age<-.05||age>direct_age_||!decode(point,item,reason)) {
        reason_="invalid_direct_goal";state_pub_->publish(state());return;
      }
      const auto before=queue_.revision();
      if(queue_.single(item,reason)){
        direct_stamp_floor_=rclcpp::Time(p->header.stamp).nanoseconds();
        if(before!=queue_.revision()&&codex_adapter_)codex_adapter_->noteExternalReplacement({item.id});
        if(before!=queue_.revision()) changed(reason);
      }
    });
    progress_=create_subscription<plan_interfaces::msg::NavigationProgress>("/g1/navigation/progress",10,
      [this](plan_interfaces::msg::NavigationProgress::ConstSharedPtr p){
        if(p->session_id==session_&&p->reached&&queue_.reached(p->generation)) changed("goal_reached");
      });
    // A seeded LIO recovery may restore the pose to a wrong place. Goals and trajectories made
    // for the old pose are dropped; the first sample is only the baseline for later changes.
    lio_info_=create_subscription<LioInfo>("/point_lio_enhance/lio_info",rclcpp::SensorDataQoS(),[this](LioInfo::ConstSharedPtr m){
      const bool changed_count=have_recovery_count_&&m->recovery_count!=recovery_count_;
      recovery_count_=m->recovery_count;have_recovery_count_=true;
      if(!changed_count)return;
      clearQueue();changed("lio_recovery");
      RCLCPP_WARN(get_logger(),"LIO recovery count changed to %u; queue cleared and active goal cancelled",m->recovery_count);
    });
    preview_=create_client<Preview>("/g1/navigation/preview_segment");
    timer_=create_wall_timer(std::chrono::seconds(1),[this]{abandonStaleRestore();prefetch();});
    direct_stamp_floor_=now().nanoseconds()+50000000;
    changed("ready"); // Latched inactive command also cancels an earlier session on startup.
    if(declare_parameter("codex_adapter",false)) {
      codex_adapter_=std::make_unique<wp::CodexQueueAdapter>(*this,queue_,frame_,session_,
        [this](const std::string &reason){changed(reason);},[this]{return state();},[this]{clearQueue();},
        [this]{return last_persist_ok_;});
      // A finished manual step leaves the robot off its trajectory: same route, new
      // execution identity, so planner and tracker start again from the present pose.
      codex_adapter_->setReplan([this]{if(queue_.replan())changed("manual_step_replan");});
      codex_adapter_->setRestorePending(pending_restore_);
    }
    odom_=create_subscription<nav_msgs::msg::Odometry>("/Odometry_to_base_link",rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m){onOdom(*m);});
    // The actuator bridge runs outside this group and survives its restarts. Its
    // fence is the last time the robot was moved directly, stopped, paused or
    // taken over: a route saved before that no longer describes where to go.
    control_=create_subscription<std_msgs::msg::String>("/g1/navigation/bridge_state",
      rclcpp::QoS(1).reliable().transient_local(),[this](std_msgs::msg::String::ConstSharedPtr m){
        Json::CharReaderBuilder builder;Json::Value value;std::string error;
        std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
        if(reader->parse(m->data.data(),m->data.data()+m->data.size(),&value,&error)&&value.isObject()&&
           value["queue_barrier_wall_ns"].isIntegral())
          control_barrier_wall_ns_=std::max<std::int64_t>(control_barrier_wall_ns_,value["queue_barrier_wall_ns"].asInt64());
      });
  }
private:
  static std::int64_t wallNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
  }
  // Empties the queue and fences external PoseStamped goals stamped before now + 50 ms.
  // The caller publishes the new generation through changed().
  void clearQueue() {
    queue_.clear();direct_stamp_floor_=std::max(direct_stamp_floor_,now().nanoseconds()+50000000);
    if(pending_restore_) {
      // An explicit clear while the old route still waits for its anchor discards it.
      pending_restore_=false;
      if(codex_adapter_)codex_adapter_->setRestorePending(false);
      RCLCPP_WARN(get_logger(),"Persisted queue discarded by an explicit clear before it was re-anchored");
    }
  }
  bool decode(const Waypoint &input,wp::Item &out,std::string &reason) const {
    if(input.pose.header.frame_id!=frame_) {reason="wrong_frame";return false;}
    const auto &p=input.pose.pose.position;const auto&q=input.pose.pose.orientation;
    const double n=std::hypot(std::hypot(q.x,q.y),std::hypot(q.z,q.w));
    if(!std::isfinite(n)||n<1e-9){reason="invalid_orientation";return false;}
    const double x=q.x/n,y=q.y/n,z=q.z/n,w=q.w/n;
    out={input.id,p.x,p.y,p.z,std::atan2(2*(w*z+x*y),1-2*(y*y+z*z)),input.has_yaw};
    if(!wp::valid(out)){reason="invalid_waypoint";return false;}return true;
  }
  Waypoint encode(const wp::Item &item) const {
    Waypoint p;p.id=item.id;p.pose.header.frame_id=frame_;p.pose.header.stamp=now();
    p.pose.pose.position.x=item.x;p.pose.pose.position.y=item.y;p.pose.pose.position.z=item.z;
    p.pose.pose.orientation.z=std::sin(item.yaw/2);p.pose.pose.orientation.w=std::cos(item.yaw/2);
    p.has_yaw=item.has_yaw;return p;
  }
  State state() const {
    State s;s.header.frame_id=frame_;s.header.stamp=now();s.session_id=session_;
    s.revision=queue_.revision();s.generation=queue_.generation();s.completed=queue_.completed();
    if(queue_.active())s.active_id=queue_.active()->id;
    for(const auto &p:queue_.intermediates())s.intermediates.push_back(encode(p));
    s.has_final=queue_.hasFinal();if(s.has_final)s.final_goal=encode(queue_.finalGoal());
    s.previews=cache_;s.reason=reason_;return s;
  }
  void changed(const std::string &reason) {
    reason_=reason;cache_.clear();preview_index_=0;
    if(published_generation_!=queue_.generation()) {
      Goal g;g.header.stamp=now();g.header.frame_id=frame_;g.session_id=session_;g.map_session_id=session_;
      g.generation=queue_.generation();g.control_epoch=g.generation;g.active=queue_.active()!=nullptr;g.intermediate=queue_.intermediate();
      if(g.active){g.waypoint_id=queue_.active()->id;g.pose=encode(*queue_.active()).pose.pose;
        g.queue_has_yaw=queue_.active()->has_yaw;}
      goal_pub_->publish(g);published_generation_=g.generation;
    }
    state_pub_->publish(state());
    if(codex_adapter_)codex_adapter_->onChanged();
    persist(true);
  }
  // ---- persistence across automatic restarts ----
  void loadStore() {
    if(store_path_.empty())return;
    auto snapshot=wp::readSnapshot(store_path_);
    if(!snapshot){wp::removeSnapshot(store_path_);return;}
    const double age=(wallNs()-snapshot->saved_wall_ns)*1e-9;
    if(!wp::fresh(*snapshot,wallNs(),restore_max_age_s_)||!snapshot->last_pose.valid) {
      RCLCPP_INFO(get_logger(),"Persisted queue from session %s ignored: age %.1f s, pose_valid=%d",
        snapshot->session.c_str(),age,snapshot->last_pose.valid?1:0);
      wp::removeSnapshot(store_path_);return;
    }
    restore_=std::move(*snapshot);pending_lineage_=true;pending_restore_=restore_.hasPending();
    RCLCPP_WARN(get_logger(),"Persisted queue from session %s (%zu intermediates, final=%d, age %.1f s) %s",
      restore_.session.c_str(),restore_.intermediates.size(),restore_.final?1:0,age,
      pending_restore_?"waits for the first pose to re-anchor and continue":"carries no pending points; only its session lineage is kept");
  }
  void abandonStaleRestore() {
    if(!pending_restore_&&!pending_lineage_)return;
    if(wp::fresh(restore_,wallNs(),restore_max_age_s_))return;
    RCLCPP_WARN(get_logger(),"Persisted queue expired before the first pose arrived; discarded");
    pending_restore_=false;pending_lineage_=false;
    if(codex_adapter_)codex_adapter_->setRestorePending(false);
    persist(true);
  }
  void restore() {
    const wp::Pose anchor=pose_;
    if((pending_restore_||pending_lineage_)&&control_barrier_wall_ns_>restore_.saved_wall_ns) {
      // Offsets and old-session coordinates assume the robot stood still while
      // localization restarted; a direct move, stop or takeover broke that.
      RCLCPP_WARN(get_logger(),"Persisted queue from session %s discarded: the robot was moved directly, stopped or "
        "taken over after it was saved",restore_.session.c_str());
      pending_restore_=false;pending_lineage_=false;
      if(codex_adapter_)codex_adapter_->setRestorePending(false);
      persist(true);
      return;
    }
    if(pending_lineage_) {
      previous_session_=restore_.session;previous_pose_=restore_.last_pose;pending_lineage_=false;
      if(codex_adapter_)codex_adapter_->setSessionLineage(previous_session_,previous_pose_,anchor);
    }
    if(!pending_restore_)return;
    pending_restore_=false;
    std::string reason;std::size_t restored=0;
    for(const auto &stored:restore_.intermediates) {
      if(queue_.add(wp::reanchor(stored.item,stored.rel,anchor),reason))++restored;
      else RCLCPP_WARN(get_logger(),"Restoring intermediate %s failed: %s",stored.item.id.c_str(),reason.c_str());
    }
    if(restore_.final&&!restore_.completed) {
      if(queue_.setFinal(wp::reanchor(restore_.final->item,restore_.final->rel,anchor),reason,false))++restored;
      else RCLCPP_WARN(get_logger(),"Restoring final %s failed: %s",restore_.final->item.id.c_str(),reason.c_str());
    }
    restore_count_=restore_.restore_count+1;
    if(codex_adapter_)codex_adapter_->importRecords(restore_.records,restore_count_,restore_.session);
    RCLCPP_WARN(get_logger(),"Restored %zu queue points from session %s at anchor (%.2f, %.2f, yaw %.2f); execution continues",
      restored,restore_.session.c_str(),anchor.x,anchor.y,anchor.yaw);
    changed("restored_after_restart");
  }
  void persist(bool force) {
    if(store_path_.empty()||pending_restore_)return;
    const auto now_steady=std::chrono::steady_clock::now();
    if(!force&&now_steady-last_persist_<std::chrono::duration<double>(persist_period_s_))return;
    last_persist_=now_steady;
    wp::Snapshot s;s.saved_wall_ns=wallNs();s.session=session_;s.previous_session=previous_session_;
    s.restore_count=restore_count_;s.last_pose=pose_;s.completed=queue_.completed();
    for(const auto &p:queue_.intermediates())
      s.intermediates.push_back({p,pose_.valid?wp::relative(pose_,p):wp::Relative{}});
    if(queue_.hasFinal())
      s.final=wp::StoredItem{queue_.finalGoal(),pose_.valid?wp::relative(pose_,queue_.finalGoal()):wp::Relative{}};
    if(codex_adapter_)s.records=codex_adapter_->exportRecords();
    last_persist_ok_=wp::writeSnapshot(store_path_,s);
    if(!last_persist_ok_)
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Persisting the queue to %s failed",store_path_.c_str());
  }
  void onOdom(const nav_msgs::msg::Odometry &m) {
    if(m.header.frame_id!=frame_||m.child_frame_id!=body_frame_)return;
    const auto &q=m.pose.pose.orientation;
    const double n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    if(!std::isfinite(n)||std::abs(n-1)>.05)return;
    wp::Pose next{m.pose.pose.position.x,m.pose.pose.position.y,
      std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
      static_cast<std::int64_t>(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec,true};
    // After a long gap the speed bound cannot be evaluated; accept and restart the chain.
    const bool gap=pose_.valid&&next.stamp_ns-pose_.stamp_ns>2000000000LL;
    if(!gap&&!wp::plausible(pose_,next,max_speed_)) {
      ++implausible_poses_;
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Ignored implausible pose for queue offsets (%llu so far)",
        static_cast<unsigned long long>(implausible_poses_));
      return;
    }
    pose_=next;
    if(pending_restore_||pending_lineage_)restore();
    if(codex_adapter_)codex_adapter_->setPose(pose_);
    persist(false);
  }
  void prefetch() {
    if(pending_ && std::chrono::steady_clock::now()-preview_started_>std::chrono::seconds(3)) {
      // Foxy's Client has no remove_pending_request API. Replacing this sole
      // advisory client releases its pending map; a token fences late callbacks.
      ++preview_request_id_;pending_=false;preview_.reset();
      preview_=create_client<Preview>("/g1/navigation/preview_segment");
    }
    if(!previews_enabled_||pending_||!queue_.active()||!preview_->service_is_ready())return;
    std::vector<wp::Item> points=queue_.intermediates();points.push_back(queue_.finalGoal());
    if(points.size()<2)return;
    preview_index_%=points.size()-1;
    const auto a=points[preview_index_],b=points[preview_index_+1];++preview_index_;
    auto request=std::make_shared<Preview::Request>();request->start=encode(a).pose.pose.position;request->goal=encode(b).pose.pose.position;
    const auto revision=queue_.revision();pending_=true;
    const auto request_id=++preview_request_id_;preview_started_=std::chrono::steady_clock::now();
    // At most one request remains outstanding, even if the planner disappears.
    // A queue edit never permits an old response to repopulate its cache.
    preview_->async_send_request(request,[this,revision,a,b,request_id](rclcpp::Client<Preview>::SharedFuture future){
      if(request_id!=preview_request_id_)return;
      pending_=false;
      if(revision!=queue_.revision())return;
      std::shared_ptr<Preview::Response> response;
      try {response=future.get();} catch(const std::exception &error) {
        RCLCPP_WARN(get_logger(),"Preview request failed: %s",error.what());return;
      }
      if(!response->accepted)return;
      auto p=response->preview;p.from_id=a.id;p.to_id=b.id;
      cache_.erase(std::remove_if(cache_.begin(),cache_.end(),[&](const auto &c){return c.from_id==a.id&&c.to_id==b.id;}),cache_.end());
      if(cache_.size()<4)cache_.push_back(std::move(p));
      state_pub_->publish(state());
    });
  }
  wp::Queue queue_;std::string frame_,session_,reason_;double direct_age_{};std::int64_t direct_stamp_floor_{};
  std::uint32_t recovery_count_{};bool have_recovery_count_{false};
  bool previews_enabled_{true},pending_{false};std::uint64_t published_generation_{},preview_request_id_{};std::size_t preview_index_{};
  std::chrono::steady_clock::time_point preview_started_;
  std::vector<plan_interfaces::msg::NavigationSegmentPreview> cache_;
  std::string store_path_,body_frame_,previous_session_;double restore_max_age_s_{30},persist_period_s_{.2},max_speed_{1.5};
  wp::Pose pose_,previous_pose_;wp::Snapshot restore_;bool pending_restore_{false},pending_lineage_{false};
  std::uint64_t restore_count_{},implausible_poses_{};std::int64_t control_barrier_wall_ns_{};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr control_;
  std::chrono::steady_clock::time_point last_persist_;
  bool last_persist_ok_{true};
  rclcpp::Publisher<Goal>::SharedPtr goal_pub_;rclcpp::Publisher<State>::SharedPtr state_pub_;
  rclcpp::Service<Manage>::SharedPtr service_;rclcpp::Client<Preview>::SharedPtr preview_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr direct_;
  rclcpp::Subscription<plan_interfaces::msg::NavigationProgress>::SharedPtr progress_;
  rclcpp::Subscription<LioInfo>::SharedPtr lio_info_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<wp::CodexQueueAdapter> codex_adapter_;
};
int main(int argc,char **argv){
  rclcpp::init(argc,argv);
  // Queue mutations all remain in the mutually-exclusive default group.
  // The second thread only lets an explicit SDK resume reply complete.
  auto node=std::make_shared<WaypointQueueNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),2);
  executor.add_node(node);executor.spin();rclcpp::shutdown();return 0;
}
