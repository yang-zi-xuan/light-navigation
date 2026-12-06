#define G1_FORWARD_NODE_TEST
#include "../src/forward_path_tracking_node.cpp"
#include <stdexcept>
static void check(bool value) {
  if (!value) throw std::runtime_error("tracker node regression");
}
struct ForwardNodeTestPeer {
  static void run(ForwardPathNode &node) {
    check(node.preview_ && !node.commands_ && node.status_);
    const auto stamp=node.now().nanoseconds();
    std::int64_t epoch=stamp-1000000000;
    auto report=[&](std::int64_t ns,bool valid=true) {
      std::ostringstream s;
      s<<std::setprecision(17)<<"{\"epoch_ns\":"<<epoch<<",\"stamp_s\":"<<ns*1e-9
       <<",\"tracking\":"<<(valid?"true":"false")<<"}";
      node.onLocalization(s.str());
    };
    auto sample=[&](std::int64_t ns,double x) {
      nav_msgs::msg::Odometry msg;
      msg.header.stamp=rclcpp::Time(ns);
      msg.header.frame_id="map";
      msg.child_frame_id="g1_base_link";
      msg.pose.pose.orientation.w=1;
      msg.pose.pose.position.x=x;
      node.onOdom(msg);
      report(ns);
    };
    sample(stamp-200000000,0);sample(stamp-100000000,0.1);
    check(node.history_.firstStamp()==stamp-200000000 && node.history_.lastStamp()==stamp-100000000);
    ForwardPathNode::Path msg;
    msg.header.stamp=rclcpp::Time(stamp);
    msg.header.frame_id="g1_base_link";msg.goal_id="request-1";
    msg.navigation_session="test";msg.navigation_generation=1;msg.inference_sequence=1;
    msg.observation_capture_stamp_ns=stamp-150000000;msg.waypoint_dt_s=0.1;
    for(int i=1;i<=10;++i) {
      geometry_msgs::msg::Pose2D p;p.x=i*0.1;msg.waypoints.push_back(p);
    }
    auto submit=[&]{node.queuePath(std::make_shared<ForwardPathNode::Path>(msg));node.tick();};
    submit();
    check(node.tracker_.hasPath() && node.id_.seq==1 && std::abs(node.capture_.x-0.05)<1e-6);
    node.tick();check(node.output_.vx>0);
    msg.navigation_generation=2;msg.inference_sequence=2;
    submit();
    check(node.previous_ && node.previous_->seq==1 && node.id_.seq==2);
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
    sample(stamp,5);
    check(!node.tracker_.hasPath() && node.reason_=="localization_reset");
    msg.navigation_generation=5;msg.inference_sequence=5;msg.observation_capture_stamp_ns=stamp;
    submit();check(!node.tracker_.hasPath());
    msg.goal_id="third-task";submit();check(node.tracker_.hasPath());
    ++epoch;report(0,false);
    check(!node.tracker_.hasPath() && node.history_.firstStamp()==0 && node.history_.lastStamp()==0);
    sample(stamp+1000000,5.001);
    check(node.history_.firstStamp()==stamp+1000000);
    msg.navigation_generation=6;msg.inference_sequence=6;
    msg.observation_capture_stamp_ns=stamp+1000000;submit();check(!node.tracker_.hasPath());
  }
};
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  auto opts=rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("preview",true)});
  auto n=std::make_shared<ForwardPathNode>(opts);
  ForwardNodeTestPeer::run(*n);
  n.reset();rclcpp::shutdown();return 0;
}
