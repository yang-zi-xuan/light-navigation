// Production callbacks and ROS outputs; no SDK or physical sensor is started.
#define G1_FORWARD_NODE_TEST
#include "../src/forward_path_tracking_node.cpp"
#include <iostream>
#include <stdexcept>
#include <thread>

void require(bool condition,const char *message){if(!condition)throw std::runtime_error(message);}

struct ForwardNodeTestPeer {
  static std::shared_ptr<ForwardPathNode> fixture(bool fusion=true){
    rclcpp::NodeOptions options;options.parameter_overrides({rclcpp::Parameter("fusion_mode",fusion)});
    return std::make_shared<ForwardPathNode>(options);
  }
  static void odom(ForwardPathNode &node,double x=0){
    nav_msgs::msg::Odometry message;message.header.stamp=node.now();message.header.frame_id="map";
    message.child_frame_id="g1_base_link";message.pose.pose.orientation.w=1;message.pose.pose.position.x=x;
    node.onOdom(message);
  }
  static plan_interfaces::msg::NavigationGoal goal(ForwardPathNode &node,const char *id,double x){
    plan_interfaces::msg::NavigationGoal value;value.header.frame_id="map";
    // Fusion goal sampling age and routing metadata do not grant motion permission.
    value.header.stamp=rclcpp::Time(node.now().nanoseconds()-10000000000LL);
    value.map_session_id="arbitrary-old-session";value.control_epoch=0;value.generation=0;
    value.goal_id=id;value.x=x;value.has_yaw=false;return value;
  }
  static plan_interfaces::msg::MincoTrajectory trajectory(ForwardPathNode &node,const char *id,double x){
    plan_interfaces::msg::MincoTrajectory value;value.header.stamp=node.now();value.header.frame_id="map";
    value.map_session_id="different-session";value.control_epoch=999;value.generation=4;value.goal_id=id;
    value.piece_n=1;value.times={5};value.tail_position[0]=x;value.has_terminal_yaw=false;return value;
  }
  static void run(){
    auto node=fixture();
    auto observer=std::make_shared<rclcpp::Node>("forward_execution_observer");
    std::vector<plan_interfaces::msg::CmdVelOri> commands;
    auto subscription=observer->create_subscription<plan_interfaces::msg::CmdVelOri>(
      "/g1/cmd_vel_ori",100,[&](plan_interfaces::msg::CmdVelOri::ConstSharedPtr value){commands.push_back(*value);});
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(observer);
    auto pump=[&](double seconds){
      const auto deadline=steadyNow()+seconds;
      do{executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(2));}while(steadyNow()<deadline);
    };
    const auto deadline=steadyNow()+2;
    while(node->cmd_pub_->get_subscription_count()==0&&steadyNow()<deadline)pump(.01);
    require(node->cmd_pub_->get_subscription_count()>0,"command observer discovery failed");

    // No LIO message and no NavigationControl message are necessary.
    odom(*node);node->onFusionGoal(goal(*node,"A",3));node->onTrajectory(trajectory(*node,"A",3));
    node->tick();pump(.02);
    require(node->have_path_&&!commands.empty()&&commands.back().v_x>0,
      "LIO, initial control or mismatching routing metadata blocked a valid path");
    // Refresh only the original upstream odometry requirement beyond 0.5s.
    const auto no_control_until=steadyNow()+.65;
    while(steadyNow()<no_control_until){odom(*node);node->tick();pump(.02);}
    require(node->have_path_&&commands.back().v_x>0,"absent control heartbeat stopped a valid path");
    auto replacement=trajectory(*node,"A",3);replacement.generation=0;replacement.control_epoch=0;
    replacement.map_session_id="older-again";node->onTrajectory(replacement);node->tick();pump(.02);
    require(node->have_path_&&node->active_==node->requested_&&commands.back().v_x>0,
      "old session/epoch/generation rejected a geometrically valid replacement");

    // Explicit stop remains a command, persistent until explicitly re-enabled.
    plan_interfaces::msg::NavigationControl control;control.enabled=false;control.reason="operator_pause";
    node->onControl(control);node->onFusionGoal(goal(*node,"late",4));
    node->onTrajectory(trajectory(*node,"late",4));odom(*node);node->tick();pump(.02);
    require(!node->have_path_&&!node->have_goal_&&commands.back().v_x==0&&commands.back().v_yaw==0,
      "explicit pause allowed motion or a late packet to recreate its path");
    control.enabled=true;control.replacement_goal_id="late";node->onControl(control);
    require(node->have_goal_&&node->requested_.goal=="late"&&!node->have_path_,
      "goal received before enable was lost instead of applied by the named enable");
    odom(*node);node->onTrajectory(trajectory(*node,"late",4));node->tick();pump(.02);
    require(node->have_path_&&commands.back().v_x>0,"named enable failed to execute its already staged goal");
    control.enabled=false;node->onControl(control);
    node->onFusionGoal(goal(*node,"cleared-by-second-pause",4));
    node->onControl(control);
    control.enabled=true;control.replacement_goal_id="cleared-by-second-pause";node->onControl(control);
    require(!node->have_goal_&&!node->have_path_,"a repeated explicit pause retained an earlier staged goal");
    odom(*node);node->onFusionGoal(goal(*node,"B",4));node->onTrajectory(trajectory(*node,"B",4));
    node->tick();pump(.02);require(node->have_path_&&commands.back().v_x>0,
      "ordinary enabled goal incorrectly required the enable message's target ID");

    // Route edits clear once. Repeated command delivery must keep the new path.
    control.discard_previous_path=true;control.replacement_goal_id="C";control.reason="waypoint_removed";
    node->onControl(control);pump(.02);
    require(!node->have_path_&&commands.back().v_x==0,"explicit route edit retained the removed path");
    auto next=goal(*node,"C",5);next.map_session_id=control.map_session_id;
    next.control_epoch=control.control_epoch;next.generation=control.generation;
    node->onFusionGoal(next);odom(*node);node->tick();pump(.02);
    require(commands.back().v_x==0,"a target without a new path reused the deleted route");
    node->onTrajectory(trajectory(*node,"C",5));node->onControl(control);node->tick();pump(.02);
    require(node->have_path_&&commands.back().v_x>0,"duplicate route-edit command erased the new path");
    // Explicit edit routing uses only its named goal, independent of binding
    // metadata and of goal/control delivery order across separate ROS topics.
    next=goal(*node,"D",6);node->onFusionGoal(next);node->onTrajectory(trajectory(*node,"late-minco-id",6));
    control.replacement_goal_id="D";node->onControl(control);node->tick();pump(.02);
    require(node->have_path_&&node->active_.goal=="D"&&commands.back().v_x>0,
      "late edit control cleared its already active replacement or MINCO stole receipt routing");

    // These original jiarun conditions continue to govern execution.
    node->odom_received_=steadyNow()-.6;node->tick();pump(.02);
    require(node->have_path_&&commands.back().v_x==0&&node->last_reason_=="stale_odometry",
      "upstream odometry expiry was removed");
    odom(*node);node->tick();pump(.02);require(commands.back().v_x>0,"fresh odometry failed to resume the upstream path");
    const auto path_size=node->tracker_->path().size();
    auto invalid=trajectory(*node,"D",6);invalid.times={-1};node->onTrajectory(invalid);
    require(node->have_path_&&node->tracker_->path().size()==path_size,"invalid replacement revoked a valid upstream path");
    invalid=trajectory(*node,"D",9);node->onTrajectory(invalid);
    require(node->path_goal_.x==6,"upstream endpoint mismatch check was removed");
    node->last_clock_=node->now().nanoseconds()+1000000000LL;node->tick();pump(.02);
    require(!node->have_path_&&!node->have_goal_&&commands.back().v_x==0,"upstream clock reversal reset was removed");
    std::cout<<"execution: no LIO/control lease/binding gates; explicit stop/edit and original odometry/numeric checks passed\n";
  }
};
int main(int argc,char **argv){
  rclcpp::init(argc,argv);try{ForwardNodeTestPeer::run();}catch(...){rclcpp::shutdown();throw;}rclcpp::shutdown();
}
