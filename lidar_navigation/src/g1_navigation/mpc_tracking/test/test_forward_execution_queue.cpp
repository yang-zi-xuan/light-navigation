// Actual ROS outputs in an isolated domain; no SDK or physical sensor is started.
#define G1_FORWARD_NODE_TEST
#include "../src/forward_path_tracking_node.cpp"
#include <plan_interfaces/msg/navigation_waypoint.hpp>
#include <iostream>
#include <stdexcept>
#include <thread>

void require(bool condition,const char *message){if(!condition)throw std::runtime_error(message);}
struct ForwardNodeTestPeer {
  static void odom(ForwardPathNode &node,double x=0){
    nav_msgs::msg::Odometry m;m.header.stamp=node.now();m.header.frame_id="map";
    m.child_frame_id="g1_base_link";m.pose.pose.orientation.w=1;m.pose.pose.position.x=x;node.onOdom(m);
  }
  static plan_interfaces::msg::NavigationGoal goal(ForwardPathNode &node,std::uint64_t generation,double x){
    plan_interfaces::msg::NavigationGoal m;m.header.frame_id="map";m.header.stamp=node.now();
    m.session_id="queue";m.generation=generation;m.active=true;m.waypoint_id=std::to_string(generation);
    m.queue_has_yaw=false;m.pose.position.x=x;m.pose.orientation.w=1;return m;
  }
  static plan_interfaces::msg::MincoTrajectory trajectory(ForwardPathNode &node,std::uint64_t generation,double x){
    plan_interfaces::msg::MincoTrajectory m;m.header.frame_id="map";m.header.stamp=node.now();
    m.navigation_session="queue";m.navigation_generation=generation;
    m.piece_n=1;m.times={5};m.tail_position[0]=x;m.has_terminal_yaw=false;return m;
  }
  static void run(){
    rclcpp::NodeOptions options;options.parameter_overrides({rclcpp::Parameter("queue.enabled",true)});
    auto node=std::make_shared<ForwardPathNode>(options);
    auto observer=std::make_shared<rclcpp::Node>("forward_execution_observer");
    std::vector<plan_interfaces::msg::CmdVelOri> commands;
    auto subscription=observer->create_subscription<plan_interfaces::msg::CmdVelOri>(
      "/g1/cmd_vel_ori",100,[&](plan_interfaces::msg::CmdVelOri::ConstSharedPtr m){commands.push_back(*m);});
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(observer);
    auto pump=[&](double seconds){
      const auto deadline=steadyNow()+seconds;
      do{executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(2));}while(steadyNow()<deadline);
    };
    const auto deadline=steadyNow()+2;
    while(node->cmd_pub_->get_subscription_count()==0&&steadyNow()<deadline)pump(.01);
    require(node->cmd_pub_->get_subscription_count()>0,"command observer discovery failed");

    odom(*node);node->onQueueGoal(goal(*node,1,3));node->onTrajectory(trajectory(*node,1,3));
    node->tick();pump(.02);
    require(node->have_path_&&!commands.empty()&&commands.back().v_x>0,
      "valid queue path required an extra LIO or manager control message");
    const auto no_control_until=steadyNow()+.65;
    while(steadyNow()<no_control_until){odom(*node);node->tick();pump(.02);}
    require(node->have_path_&&commands.back().v_x>0,"absent manager heartbeat stopped an upstream path");

    node->odom_received_=steadyNow()-.6;node->tick();pump(.02);
    require(node->have_path_&&commands.back().v_x==0&&node->last_reason_=="stale_odometry",
      "upstream odometry expiry was removed");
    odom(*node);node->tick();pump(.02);require(commands.back().v_x>0,"fresh odometry failed to resume upstream path");
    const auto path_size=node->tracker_->path().size();
    auto invalid=trajectory(*node,1,3);invalid.times={-1};node->onTrajectory(invalid);
    require(node->have_path_&&node->tracker_->path().size()==path_size,"invalid replacement revoked valid path");
    invalid=trajectory(*node,1,9);node->onTrajectory(invalid);
    require(node->path_goal_.x==3,"upstream endpoint mismatch check was removed");

    auto cancel=goal(*node,2,3);cancel.active=false;node->onQueueGoal(cancel);node->tick();pump(.02);
    require(!node->have_path_&&!node->have_goal_&&commands.back().v_x==0&&commands.back().v_yaw==0,
      "explicit queue cancellation failed to stop");
    node->onQueueGoal(goal(*node,1,3));node->onTrajectory(trajectory(*node,1,3));node->tick();pump(.02);
    require(!node->have_path_&&commands.back().v_x==0,"late cancelled generation recreated motion");
    node->onQueueGoal(goal(*node,3,4));odom(*node);node->onTrajectory(trajectory(*node,3,4));
    node->tick();pump(.02);require(node->have_path_&&commands.back().v_x>0,"new upstream queue command failed");
    node->last_clock_=node->now().nanoseconds()+1000000000LL;node->tick();pump(.02);
    require(!node->have_path_&&!node->have_goal_&&commands.back().v_x==0,"upstream clock reversal reset was removed");
    std::cout<<"queue execution: original odometry, numeric and identity checks passed\n";
    passThrough(node,executor,commands,pump);
  }
  template<class Pump>
  static void passThrough(std::shared_ptr<ForwardPathNode> node,rclcpp::executors::SingleThreadedExecutor &,
                          std::vector<plan_interfaces::msg::CmdVelOri> &commands,Pump pump){
    auto observer=std::make_shared<rclcpp::Node>("forward_pass_observer");
    std::vector<plan_interfaces::msg::NavigationProgress> progress;
    auto progress_sub=observer->create_subscription<plan_interfaces::msg::NavigationProgress>(
      "/g1/navigation/progress",100,[&](plan_interfaces::msg::NavigationProgress::ConstSharedPtr m){progress.push_back(*m);});
    rclcpp::executors::SingleThreadedExecutor local;local.add_node(observer);
    auto spin=[&](double seconds){pump(seconds);const auto end=steadyNow()+.02;
      do{local.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(2));}while(steadyNow()<end);};
    const auto deadline=steadyNow()+2;
    while(node->progress_pub_->get_subscription_count()==0&&steadyNow()<deadline)spin(.01);
    require(node->progress_pub_->get_subscription_count()>0,"progress observer discovery failed");
    auto drive=[&](double x){odom(*node,x);node->tick();spin(.02);};

    // An intermediate is passed at the pass radius without a stop or a zero command.
    auto first=goal(*node,10,3);first.intermediate=true;
    odom(*node,0);node->onQueueGoal(first);node->onTrajectory(trajectory(*node,10,3));drive(0);
    require(node->have_path_&&commands.back().v_x>0,"intermediate segment did not start");
    progress.clear();drive(2.65);
    require(node->passing_&&!progress.empty()&&progress.back().generation==10&&progress.back().reason=="waypoint_passed",
      "intermediate inside the pass radius was not reported as passed");
    require(commands.back().v_x>0,"passing an intermediate stopped the robot");
    const auto passes=progress.size();drive(2.7);
    require(progress.size()==passes,"a passed intermediate was reported twice");

    // The queue moves on: the old path keeps the robot moving until the next trajectory arrives.
    node->onQueueGoal(goal(*node,11,6));drive(2.75);
    require(node->passing_&&node->have_path_&&commands.back().v_x>0,"switching to the next point stopped the robot");
    drive(2.8);require(commands.back().v_x>0,"old path end before the next trajectory stopped the robot");
    node->onTrajectory(trajectory(*node,11,6));
    require(!node->passing_,"the next segment's trajectory did not end the pass");
    drive(2.85);require(commands.back().v_x>0,"next segment did not continue at speed");

    // The final goal keeps the original arrival: stop and report goal_reached.
    progress.clear();drive(5.7);
    require(commands.back().v_x==0&&!progress.empty()&&progress.back().reason=="goal_reached"&&progress.back().generation==11,
      "final goal no longer stops on arrival");

    // An appended final turns the executing final into an intermediate for the same generation.
    auto appended=goal(*node,12,9);odom(*node,6);node->onQueueGoal(appended);node->onTrajectory(trajectory(*node,12,9));drive(6);
    plan_interfaces::msg::NavigationQueueState state;state.session_id="queue";state.generation=12;state.has_final=true;
    plan_interfaces::msg::NavigationWaypoint active;active.id="12";state.intermediates.push_back(active);state.active_id="12";
    node->onQueueState(state);progress.clear();drive(8.65);
    require(node->passing_&&!progress.empty()&&progress.back().reason=="waypoint_passed",
      "queue state promotion to intermediate was ignored");

    // If the queue never moves on, the pass expires and the point is arrived at normally.
    progress.clear();node->pass_started_=steadyNow()-node->pass_hold_s_-.1;drive(8.7);
    require(!node->passing_&&commands.back().v_x==0&&!progress.empty()&&progress.back().reason=="goal_reached"&&
      progress.back().generation==12,"expired pass did not fall back to normal arrival");
    std::cout<<"queue execution: intermediate pass-through checks passed\n";
  }
};
int main(int argc,char **argv){rclcpp::init(argc,argv);try{ForwardNodeTestPeer::run();}catch(...){rclcpp::shutdown();throw;}rclcpp::shutdown();}
