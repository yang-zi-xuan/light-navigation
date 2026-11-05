// Production queue callbacks retain upstream execution and optional terminal yaw.
#define G1_FORWARD_NODE_TEST
#include "../src/forward_path_tracking_node.cpp"
#include <stdexcept>

void require(bool condition,const char *reason){if(!condition)throw std::runtime_error(reason);}
struct ForwardNodeTestPeer {
  static void run(){
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("queue.enabled",true)});
    auto node=std::make_shared<ForwardPathNode>(options);
    auto goal=[&](std::uint64_t generation,double x,bool has_yaw=false){
      plan_interfaces::msg::NavigationGoal value;value.header.frame_id="map";
      value.header.stamp=node->now();value.session_id="queue";value.generation=generation;
      value.active=true;value.waypoint_id=std::to_string(generation);value.queue_has_yaw=has_yaw;
      value.pose.position.x=x;value.pose.orientation.w=1;return value;
    };
    auto trajectory=[&](std::uint64_t generation,double x){
      plan_interfaces::msg::MincoTrajectory value;value.header.frame_id="map";value.header.stamp=node->now();
      value.navigation_session="queue";value.navigation_generation=generation;
      value.piece_n=1;value.times={5};value.tail_position[0]=x;return value;
    };
    node->onQueueGoal(goal(1,3));node->onTrajectory(trajectory(1,3));
    require(node->have_path_,"queue path was not activated");
    const auto path_size=node->tracker_->path().size();
    node->onQueueGoal(goal(1,3));
    require(node->have_path_&&node->tracker_->path().size()==path_size,
      "duplicate active identity interrupted an unchanged path");
    const auto reached=node->tracker_->step({3,0,1.5},.01,0);
    require(reached.reason=="goal_reached"&&reached.yaw==0,"unspecified terminal heading forced rotation");

    node->onQueueGoal(goal(2,4,true));
    require(!node->have_path_,"new queue generation retained a previous target path");
    node->onTrajectory(trajectory(1,4));
    require(!node->have_path_,"old queue generation replaced the requested path");
    auto no_heading_metadata=trajectory(2,4);no_heading_metadata.has_terminal_yaw=false;
    node->onTrajectory(no_heading_metadata);
    require(node->have_path_,"explicit-heading queue path failed");
    const auto align=node->tracker_->step({4,0,1.5},.01,0);
    require(align.reason!="goal_reached"&&std::abs(align.yaw)>0,
      "trajectory metadata overrode the requested terminal heading");
    auto cancel=goal(3,4);cancel.active=false;node->onQueueGoal(cancel);
    require(!node->have_path_&&!node->have_goal_,"inactive queue command did not cancel execution");

    options.parameter_overrides({rclcpp::Parameter("queue.enabled",true),
      rclcpp::Parameter("forward.cruise_speed_m_s",1e308)});
    auto extreme=std::make_shared<ForwardPathNode>(options);
    auto dense_goal=goal(1,5);dense_goal.header.stamp=extreme->now();extreme->onQueueGoal(dense_goal);
    auto dense=trajectory(1,5);dense.header.stamp=extreme->now();extreme->onTrajectory(dense);
    require(extreme->have_path_&&extreme->tracker_->path().size()>10000&&extreme->tracker_->path().size()<=20001,
      "extreme finite cruise speed lost bounded trajectory sampling");
  }
};
int main(int argc,char **argv){rclcpp::init(argc,argv);try{ForwardNodeTestPeer::run();}catch(...){rclcpp::shutdown();throw;}rclcpp::shutdown();}
