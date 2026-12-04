// Actual ROS outputs in an isolated domain; no SDK or physical sensor is started.
#define G1_FORWARD_NODE_TEST
#include "../src/forward_path_tracking_node.cpp"
#include <iostream>
#include <stdexcept>
#include <thread>

void require(bool condition,const char *message){if(!condition)throw std::runtime_error(message);}
struct ForwardNodeTestPeer {
  static void odom(ForwardPathNode &node,double x=0){
    nav_msgs::msg::Odometry m;m.header.stamp=node.now();m.header.frame_id="map";
    m.child_frame_id="g1_base_link";m.pose.pose.orientation.w=1;m.pose.pose.position.x=x;node.onOdom(m);
  }
  static void run() {
    auto node=std::make_shared<ForwardPathNode>();
    auto observer=std::make_shared<rclcpp::Node>("lightnav_execution_observer");
    std::vector<plan_interfaces::msg::CmdVelOri> commands;
    auto subscription=observer->create_subscription<plan_interfaces::msg::CmdVelOri>(
      "/g1/cmd_vel_ori",100,[&](plan_interfaces::msg::CmdVelOri::ConstSharedPtr message) {
        commands.push_back(*message);
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(observer);
    const auto pump=[&](double seconds) {
      const auto deadline=steadyNow()+seconds;
      do {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      } while(steadyNow()<deadline);
    };
    const auto deadline=steadyNow()+2;
    while((subscription->get_publisher_count()==0 || node->cmd_pub_->get_subscription_count()==0) &&
          steadyNow()<deadline) pump(.01);
    require(subscription->get_publisher_count()>0 && node->cmd_pub_->get_subscription_count()>0,
      "LightNav command observer discovery failed");

    const auto makePair=[&](std::uint64_t generation,double x,double y) {
      geometry_msgs::msg::PoseStamped goal;
      goal.header.stamp=node->now();
      goal.header.frame_id="map";
      goal.pose.position.x=x;
      goal.pose.position.y=y;
      goal.pose.orientation.z=std::sin(-.4/2);
      goal.pose.orientation.w=std::cos(-.4/2);
      plan_interfaces::msg::MincoTrajectory trajectory;
      trajectory.header=goal.header;
      trajectory.goal_id=std::to_string(generation);
      trajectory.navigation_session="lightnav";
      trajectory.navigation_generation=generation;
      trajectory.has_terminal_yaw=true;
      trajectory.terminal_yaw=-.4;
      trajectory.piece_n=2;
      trajectory.times={.2,.2};
      trajectory.waypoint_yaws={0.0,.6,-.4};
      trajectory.tail_position[0]=x;
      trajectory.tail_position[1]=y;
      geometry_msgs::msg::Point point;
      point.x=x/2;
      point.y=y/2;
      trajectory.points.push_back(point);
      return std::make_pair(goal,trajectory);
    };
    plan_interfaces::srv::CancelLightNavTracking::Request idle;
    idle.session_id="idle";
    plan_interfaces::srv::CancelLightNavTracking::Response idle_reply;
    node->cancelLightNav(idle,idle_reply);
    require(idle_reply.stopped && !node->tracker_.hasPath(),"idle tracker did not acknowledge cancel");

    auto first=makePair(1,3,1);
    node->onTrajectory(first.second);
    require(!node->tracker_.hasPath(),"trajectory alone started LightNav");
    node->onGoal(first.first);
    require(node->tracker_.hasPath() && node->navigation_generation_==1,"trajectory-first pair did not start");
    require(std::abs(node->tracker_.path()[1].heading-.6)<1e-12,"interior yaw was replaced by a path tangent");
    odom(*node);
    node->tick();
    pump(.02);
    require(!commands.empty() && commands.back().v_x>0 && commands.back().v_y>0,
      "matching LightNav pair did not publish forward and lateral motion");

    node->odom_received_=steadyNow()-.6;
    node->tick();
    pump(.02);
    require(node->tracker_.hasPath() && commands.back().v_x==0 && commands.back().v_y==0,
      "stale odometry did not stop commands and retain the path");
    odom(*node);
    node->tick();
    pump(.02);
    require(commands.back().v_x>0 && commands.back().v_y>0,"fresh odometry did not resume the path");

    plan_interfaces::srv::CancelLightNavTracking::Request wrong;
    wrong.session_id="other-owner";
    wrong.through_generation=99;
    plan_interfaces::srv::CancelLightNavTracking::Response wrong_reply;
    node->cancelLightNav(wrong,wrong_reply);
    require(!wrong_reply.stopped && wrong_reply.reason=="different_session_active" &&
      node->tracker_.hasPath() && node->navigation_generation_==1,
      "wrong-session cancel cleared an active route");

    auto second=makePair(2,3,-1);
    node->onGoal(second.first);
    auto mismatched=second.second;
    mismatched.tail_position[0]+=1;
    node->onTrajectory(mismatched);
    odom(*node);
    node->tick();
    pump(.02);
    require(node->navigation_generation_==1 && commands.back().v_x>0,
      "goal alone or mismatched pair revoked an accepted trajectory");
    node->onTrajectory(second.second);
    require(node->navigation_generation_==2 && node->path_goal_.y==-1,"goal-first pair did not replace route");
    node->onGoal(first.first);
    node->onTrajectory(first.second);
    require(node->navigation_generation_==2,"older pair restored a stale route");

    auto staged=makePair(3,2,1);
    node->onGoal(staged.first);
    plan_interfaces::srv::CancelLightNavTracking::Request request;
    request.session_id="lightnav";
    request.through_generation=3;
    plan_interfaces::srv::CancelLightNavTracking::Response response;
    node->cancelLightNav(request,response);
    pump(.02);
    require(response.stopped && !node->tracker_.hasPath() &&
      commands.back().v_x==0 && commands.back().v_y==0 && commands.back().v_yaw==0,
      "LightNav cancel did not clear path and publish zero");
    node->onTrajectory(staged.second);
    auto replay=makePair(3,2,1);
    node->onGoal(replay.first);
    node->onTrajectory(replay.second);
    require(!node->tracker_.hasPath(),"cancelled generation recreated a path with a new stamp");

    auto resumed=makePair(4,2,1);
    node->onGoal(resumed.first);
    node->onTrajectory(resumed.second);
    require(node->tracker_.hasPath() && node->navigation_generation_==4,"new generation did not resume tracking");
    node->cancelLightNav(request,response);
    require(response.stopped && node->tracker_.hasPath(),"stale cancel retry stopped the new route");
    auto other=makePair(1,3,-2);
    other.second.navigation_session="new-lightnav";
    node->onTrajectory(other.second);
    request.through_generation=4;
    node->cancelLightNav(request,response);
    require(!response.stopped && response.reason=="different_session_pending" && !node->tracker_.hasPath(),
      "cancel did not preserve a staged pair from another publisher");
    node->onGoal(other.first);
    require(node->tracker_.hasPath() && node->navigation_session_=="new-lightnav",
      "scoped cancel discarded the future path of another publisher");

    node->last_clock_=node->now().nanoseconds()+1000000000LL;
    node->tick();
    pump(.02);
    require(!node->tracker_.hasPath() && commands.back().v_x==0 && commands.back().v_y==0,
      "clock reversal did not clear the active path and send zero");
    std::cout<<"LightNav pairing, replacement and cancellation checks passed\n";
  }

};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try {
    ForwardNodeTestPeer::run();
  } catch(...) {
    rclcpp::shutdown();
    throw;
  }
  rclcpp::shutdown();
}
