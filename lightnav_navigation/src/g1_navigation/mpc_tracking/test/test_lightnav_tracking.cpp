#define G1_FORWARD_NODE_TEST
#include "../src/forward_path_tracking_node.cpp"
#include <limits>
#include <stdexcept>
static void check(bool value) {
  if (!value) throw std::runtime_error("tracker node regression");
}
struct ForwardNodeTestPeer {
  static void runBody(ForwardPathNode& node) {
    check(node.tracker_.planarSpeedLimit()==0.65 && node.tracker_.yawRateLimit()==1.7);
    check(node.body_odometry_ && !node.odometry_ && !node.localization_);
    const auto now = node.now().nanoseconds();
    ForwardPathNode::BodySample sample;
    sample.header.frame_id = "body_odom";
    sample.epoch_ns = 77;
    sample.pose.orientation.w = 1;
    auto pose = [&](std::int64_t stamp, double x) {
      sample.header.stamp = rclcpp::Time(stamp);
      sample.pose.position.x = x;
      node.onBodyOdometry(sample);
    };
    pose(now-150000000, 0.);
    check(!node.localizationReady());
    sample.valid = true;
    pose(now-110000000, 1.);
    pose(now-100000000, 1.01);
    check(node.localizationReady() && node.history_.firstStamp() == now-110000000);
    ForwardPathNode::Path path;
    path.header.stamp = rclcpp::Time(now);
    path.header.frame_id = "g1_base_link";
    path.navigation_session = "body-test"; path.goal_id = "same-request";
    path.navigation_generation = 1; path.inference_sequence = 1;
    path.observation_capture_stamp_ns = now-105000000;
    path.waypoint_dt_s = 0.1;
    path.localization_revision_ns = node.localization_revision_ns_;
    for (int i=1; i<=10; ++i) {
      geometry_msgs::msg::Pose2D p; p.x=0.1*i; path.waypoints.push_back(p);
    }
    auto submit = [&]{ node.queuePath(std::make_shared<ForwardPathNode::Path>(path)); node.tick(); };
    submit();
    check(node.tracker_.hasPath() && std::abs(node.capture_.x - 1.005) < 1e-9);
    sample.valid = false;
    pose(now-120000000, 1.);
    check(node.tracker_.hasPath());  // Older invalid status arrives after healthy poses.
    sample.epoch_ns++;
    pose(now-90000000, 1.02);
    check(!node.tracker_.hasPath() && !node.localizationReady() && node.output_.vx == 0.);
    const auto revision = node.localization_revision_ns_;
    sample.valid = true; sample.epoch_ns--;
    pose(now-80000000, 1.03);
    check(!node.history_.latest());  // A delayed sample from before the loss.
    sample.epoch_ns++;
    pose(now-50000000, 5.); pose(now-40000000, 5.01);
    check(node.localizationReady());
    path.navigation_generation++; path.inference_sequence++;
    submit(); check(!node.tracker_.hasPath());
    path.localization_revision_ns = revision;
    submit(); check(!node.tracker_.hasPath());  // Old capture is outside the new history.
    path.observation_capture_stamp_ns = now-45000000;
    submit(); check(node.tracker_.hasPath() && std::abs(node.capture_.x - 5.005) < 1e-9);
  }
  static void run(ForwardPathNode &node) {
    check(node.preview_ && !node.commands_ && node.status_ && node.odometry_ && node.localization_ && !node.body_odometry_);
    const auto stamp=node.now().nanoseconds();
    std::int64_t epoch=stamp-1000000000;
    auto report=[&](std::int64_t ns,bool valid=true) {
      std::ostringstream s;
      s<<std::setprecision(17)<<"{\"epoch_ns\":"<<epoch<<",\"stamp_s\":"<<ns*1e-9
       <<",\"tracking\":"<<(valid?"true":"false")<<"}";
      node.onLocalization(s.str());
    };
    auto sample=[&](std::int64_t ns,double x,double yaw_rate=0.0) {
      nav_msgs::msg::Odometry msg;
      msg.header.stamp=rclcpp::Time(ns);
      msg.header.frame_id="map";
      msg.child_frame_id="g1_base_link";
      msg.pose.pose.orientation.w=1;
      msg.pose.pose.position.x=x;
      msg.twist.twist.linear.x=0.6;
      msg.twist.twist.linear.y=-0.2;
      msg.twist.twist.angular.z=yaw_rate;
      node.onOdom(msg);
      report(ns);
    };
    sample(stamp-200000000,0,0.3);sample(stamp-100000000,0.1,0.6);
    check(node.history_.firstStamp()==stamp-200000000 && node.history_.lastStamp()==stamp-100000000);
    check(node.motion_.value() && node.motion_.value()->vy==-0.2);
    const double filtered_rate=node.motion_.value()->yaw_rate;
    check(filtered_rate>0.3 && filtered_rate<0.6);
    sample(stamp-100000000,0.1,-1.0);
    check(node.motion_.value()->yaw_rate==filtered_rate);
    ForwardPathNode::Path msg;
    msg.header.stamp=rclcpp::Time(stamp);
    msg.header.frame_id="g1_base_link";msg.goal_id="request-1";
    msg.navigation_session="test";msg.navigation_generation=1;msg.inference_sequence=1;
    msg.observation_capture_stamp_ns=stamp-150000000;msg.waypoint_dt_s=0.1;
    msg.localization_revision_ns=node.localization_revision_ns_;
    for(int i=1;i<=10;++i) {
      geometry_msgs::msg::Pose2D p;p.x=i*0.1;msg.waypoints.push_back(p);
    }
    auto submit=[&]{node.queuePath(std::make_shared<ForwardPathNode::Path>(msg));node.tick();};
    submit();
    check(node.tracker_.hasPath() && node.id_.seq==1 && std::abs(node.capture_.x-0.05)<1e-6);
    check(node.entry_progress_ && *node.entry_progress_==node.output_.progress);
    const auto initial_entry=*node.entry_progress_;
    node.tick();check(node.output_.vx>0 && *node.entry_progress_==initial_entry);
    msg.navigation_generation=2;msg.inference_sequence=2;
    submit();
    check(node.previous_ && node.previous_->seq==1 && node.id_.seq==2);
    check(node.entry_progress_ && *node.entry_progress_==node.output_.progress);
    check(node.motion_.value()->yaw_rate==filtered_rate);
    msg.navigation_generation=3;msg.inference_sequence=3;msg.observation_capture_stamp_ns=stamp-8000000000;
    submit();check(node.id_.seq==2);
    msg.observation_capture_stamp_ns=stamp-150000000;
    node.queuePath(std::make_shared<ForwardPathNode::Path>(msg));
    check(static_cast<bool>(node.pending_));
    ForwardPathNode::Cancel::Request cancel;
    ForwardPathNode::Cancel::Response answer;
    cancel.session_id="test";cancel.through_generation=3;node.cancelPath(cancel,answer);
    check(answer.stopped && !node.tracker_.hasPath() && !node.pending_);
    submit();check(node.id_.seq==2 && !node.tracker_.hasPath());
    msg.navigation_generation=4;msg.inference_sequence=4;msg.goal_id="second-task";
    submit();check(node.tracker_.hasPath());
    const auto original_revision=node.localization_revision_ns_;
    sample(stamp-40000000,5,-0.2);
    check(!node.tracker_.hasPath() && node.reason_=="localization_reset");
    check(node.output_.vx==0 && node.output_.vy==0 && node.output_.yaw_rate==0 && node.trajectory_.empty());
    check(node.localization_revision_ns_>original_revision && !node.localizationReady());
    check(node.motion_.value() && node.motion_.value()->yaw_rate==-0.2);
    msg.navigation_generation=5;msg.inference_sequence=5;
    msg.observation_capture_stamp_ns=stamp-40000000;
    submit();check(!node.tracker_.hasPath());
    msg.localization_revision_ns=node.localization_revision_ns_;
    submit();check(!node.tracker_.hasPath()); // Only a single confirmed scan yet.
    sample(stamp-10000000,5.01);
    check(node.localizationReady());
    msg.observation_capture_stamp_ns=stamp-70000000;
    submit();check(!node.tracker_.hasPath()); // Would interpolate across the jump.
    msg.observation_capture_stamp_ns=stamp-25000000;
    submit();check(node.tracker_.hasPath() && node.id_.goal=="second-task" && !node.previous_);
    check(node.capture_.x>5 && node.trajectory_.at(1).x>5);

    // A model-stop answer for the old revision must not stop resumed motion or
    // advance the explicit-cancel fence. A stop from a current frame still works.
    ForwardPathNode::Cancel::Request model_stop;
    model_stop.session_id="test";model_stop.through_generation=5;
    model_stop.expected_localization_revision_ns=original_revision;
    model_stop.observation_capture_stamp_ns=stamp-150000000;
    auto conditional_stop=[&] {
      ForwardPathNode::Cancel::Response reply;
      node.cancelPath(model_stop,reply);
      return reply;
    };
    check(conditional_stop().reason=="localization_changed" && node.tracker_.hasPath());
    check(node.cancelled_.at("test")==3);
    model_stop.expected_localization_revision_ns=node.localization_revision_ns_;
    check(!conditional_stop().stopped && node.tracker_.hasPath()); // Old frame cannot be relabelled.
    model_stop.observation_capture_stamp_ns=stamp-25000000;
    check(conditional_stop().stopped && !node.tracker_.hasPath());
    msg.navigation_generation=6;msg.inference_sequence=6;submit();check(node.tracker_.hasPath());

    const auto same_epoch_revision=node.localization_revision_ns_;
    ++epoch;report(0,false);
    check(!node.tracker_.hasPath() && node.history_.firstStamp()==0 && node.history_.lastStamp()==0);
    check(!node.motion_.value() && node.localization_revision_ns_>same_epoch_revision);
    cancel.through_generation=7;
    node.cancelPath(cancel,answer); // Explicit stop while waiting for localization.
    check(answer.stopped);
    sample(stamp+1000000,5.001,std::numeric_limits<double>::quiet_NaN());
    check(node.history_.firstStamp()==stamp+1000000);
    check(!node.motion_.value()); // No valid twist or pose pair in this epoch yet.
    sample(stamp+2000000,5.002);
    msg.localization_revision_ns=node.localization_revision_ns_;
    msg.navigation_generation=7;msg.inference_sequence=7;
    msg.observation_capture_stamp_ns=stamp+1000000;submit();check(!node.tracker_.hasPath());
    msg.goal_id="third-task";msg.navigation_generation=8;msg.inference_sequence=1;
    submit();check(node.tracker_.hasPath());

    node.clearOdometry();
    sample(stamp-900000000,1);sample(stamp-800000000,1.1);
    node.tick();
    check(node.reason_=="localization_lost" && !node.tracker_.hasPath() && !node.localizationReady());
    const auto lost_revision=node.localization_revision_ns_;
    node.tick();
    check(node.localization_revision_ns_==lost_revision);
    sample(stamp+3000000,6);sample(stamp+4000000,6.001);
    msg.localization_revision_ns=lost_revision;msg.navigation_generation=9;msg.inference_sequence=2;
    msg.observation_capture_stamp_ns=stamp+3500000;
    submit();check(node.localizationReady() && node.tracker_.hasPath() && node.id_.goal=="third-task");
  }
};

static void checkPoseOnlyMotion() {
  using namespace g1_forward;
  MotionEstimate estimate;
  const Pose from{0,0,kPi-0.05}, to{-0.1,0,-kPi+0.05};
  estimate.update(0,{},100000000,from,std::nullopt);
  check(!estimate.value());
  estimate.update(100000000,from,200000000,to,std::nullopt);
  check(estimate.value() && std::abs(estimate.value()->yaw_rate-1.0)<1e-9);
  check(std::abs(estimate.value()->vx-1)<0.001 && std::abs(estimate.value()->vy)<1e-9);
  estimate.update(200000000,to,900000000,from,std::nullopt);
  check(!estimate.value()); // No differentiation across a scan gap.
}

int main(int argc,char **argv) {
  checkPoseOnlyMotion();
  rclcpp::init(argc,argv);
  auto opts=rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("preview",true)});
  auto n=std::make_shared<ForwardPathNode>(opts);
  ForwardNodeTestPeer::run(*n);
  n.reset();
  opts.append_parameter_override("planar_speed_limit_mps", 0.65);
  opts.append_parameter_override("yaw_rate_limit_rad_s", 1.7);
  opts.append_parameter_override("odometry_source", std::string("body"));
  n=std::make_shared<ForwardPathNode>(opts);
  ForwardNodeTestPeer::runBody(*n);
  n.reset();rclcpp::shutdown();return 0;
}
