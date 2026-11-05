// Receipt metadata and optional terminal heading use the production callbacks.
#define G1_FORWARD_NODE_TEST
#include "../src/forward_path_tracking_node.cpp"
#include <stdexcept>
void require(bool condition,const char *reason){if(!condition)throw std::runtime_error(reason);}
struct ForwardNodeTestPeer {
  static void run(){
    rclcpp::NodeOptions options;options.parameter_overrides({rclcpp::Parameter("fusion_mode",true)});
    auto node=std::make_shared<ForwardPathNode>(options);
    auto goal=[&](const char *id,double x){
      plan_interfaces::msg::NavigationGoal value;value.header.frame_id="map";value.goal_id=id;
      value.x=x;value.has_yaw=false;return value;
    };
    auto trajectory=[&](const char *id,double x){
      plan_interfaces::msg::MincoTrajectory value;value.header.frame_id="map";value.header.stamp=node->now();
      value.goal_id=id;value.piece_n=1;value.times={5};value.tail_position[0]=x;return value;
    };
    node->onFusionGoal(goal("A",3));node->onTrajectory(trajectory("A",3));
    require(node->have_path_&&node->active_.goal=="A","receipt goal ID was not attached to active path");
    node->onFusionGoal(goal("B",4));
    require(node->have_path_&&node->active_.goal=="A"&&node->requested_.goal=="B",
      "normal target replacement interrupted the classic continuous path");
    auto stale_heading=trajectory("B",4);stale_heading.has_terminal_yaw=true;
    node->onTrajectory(stale_heading);
    require(node->have_path_&&node->active_.goal=="B","replacement path lost receipt routing ID");
    const auto reached=node->tracker_->step({4,0,1.5},.01,0);
    require(reached.reason=="goal_reached"&&reached.yaw==0,"unspecified terminal heading forced a rotation");
    auto heading_goal=goal("heading",5);heading_goal.has_yaw=true;heading_goal.yaw=0;
    node->onFusionGoal(heading_goal);
    auto missing_heading=trajectory("old-minco-routing-id",5);missing_heading.has_terminal_yaw=false;
    node->onTrajectory(missing_heading);
    require(node->have_path_&&node->active_.goal=="heading","MINCO metadata blocked the requested heading target");
    const auto align=node->tracker_->step({5,0,1.5},.01,0);
    require(align.reason!="goal_reached"&&std::abs(align.yaw)>0,
      "MINCO heading metadata overrode the user's explicit terminal heading");
    // The bounded sampling repair remains numerical, independent of permission.
    options.parameter_overrides({rclcpp::Parameter("fusion_mode",true),rclcpp::Parameter("forward.cruise_speed_m_s",1e308)});
    auto extreme=std::make_shared<ForwardPathNode>(options);extreme->onFusionGoal(goal("C",5));
    auto dense=trajectory("C",5);dense.header.stamp=extreme->now();extreme->onTrajectory(dense);
    require(extreme->have_path_&&extreme->tracker_->path().size()>10000&&extreme->tracker_->path().size()<=20001,
      "extreme finite cruise speed lost bounded trajectory sampling");
  }
};
int main(int argc,char **argv){rclcpp::init(argc,argv);try{ForwardNodeTestPeer::run();}catch(...){rclcpp::shutdown();throw;}rclcpp::shutdown();}
