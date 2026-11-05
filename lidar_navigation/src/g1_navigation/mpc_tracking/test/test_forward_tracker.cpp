#include "mpc_tracking/forward_tracker.hpp"
#include <cassert>
#include <cmath>
#include <vector>
using namespace g1_forward;
int main(){
  Tracker tracker;
  std::vector<Point> line{{0,0},{1,0},{2,0},{3,0}};
  assert(tracker.setPath(line,{3,0,0},false));
  auto output=tracker.step({0,0,0},0.01);
  assert(output.vx>=0.6&&output.vx<=1.0&&output.yaw==0);
  for(int i=0;i<200;++i)output=tracker.step({0,0,0},0.01);
  assert(output.reason=="tracking"&&output.vx==1.0);
  output=tracker.step({1,0.1,0},0.01);
  assert(output.vx>=0.6&&output.vx<=1.0&&output.progress>0.9);
  assert(tracker.setPath({{1,0},{2,0},{3,0}}, {3,0,0},true));
  output=tracker.step({1,0,0},0.01);
  assert(output.vx>0&&output.progress<0.1);
  output=tracker.step({2.75,0,0},0.01);
  assert(output.terminal&&output.vx==0&&output.reason=="goal_reached");
  assert(tracker.setPath({{2,0},{3,0}}, {3,0,0},true));
  output=tracker.step({2.75,0,0},0.01);
  assert(output.terminal&&output.vx==0);
  assert(tracker.setPath({{0,0},{1,0},{2,0},{3,0}}, {3,0,1.57},false));
  const auto align1=tracker.step({2.75,0,0},0.01);
  const auto align2=tracker.step({2.75,0,0},0.01);
  assert(align1.reason=="terminal_alignment"&&align2.yaw>align1.yaw);
  assert(tracker.setPath({{0,0},{0,1},{0,2}}, {0,2,1.57},false));
  output=tracker.step({0,0,0},0.01);
  assert(output.vx==0&&output.yaw>0&&output.mode=="aligning");
  const double yaw_before=output.yaw;
  assert(tracker.setPath({{0,0},{0.1,1},{0,2}}, {0,2,1.57},true));
  output=tracker.step({0,0,0},0.01);
  assert(output.vx==0&&output.yaw>=yaw_before&&output.yaw-yaw_before<=0.02401);
  std::vector<Point> long_path;
  for(int i=0;i<=16;++i)long_path.push_back({0.5*i,0});
  assert(tracker.setPath(long_path, {8,0,0},false));
  output=tracker.step({4,0,0},0.01);
  assert(output.progress>=4.0); // The first trajectory also projects from the actual pose.
  assert(tracker.setPath(long_path, {8,0,0},true));
  output=tracker.step({4,0,0},0.01);
  assert(output.progress>=4.0&&std::abs(output.reference_yaw)<1e-9&&output.vx>0);
  assert(tracker.setPath({{0,0},{1,0},{2,0},{3,0}}, {3,0,0},false));
  for(int i=0;i<500;++i){
    output=tracker.step({0.2,0,0},0.01);
    assert(output.vx>=0.6&&output.vx<=1.0);
    if(i>200)assert(output.vx==1.0&&output.reason=="tracking");
  }
  // No obstacle data enters this API. An otherwise valid path remains trackable.
  output=tracker.step({0,0,0},0.01);
  assert(output.vx>=0.6&&!output.replan);
  // A correction which fits the walking/yaw bounds retains the walking floor.
  Tracker correction;
  assert(correction.setPath(line,{3,0,0},false));
  output=correction.step({0,0,0.12},0.01,0);
  assert(output.vx>=0.6&&output.vx<=1.0&&output.yaw<0);
  // Curvature saturation alone must not stop an otherwise accepted turn.
  Tracker tight;
  assert(tight.setPath(line,{3,0,0},false));
  output=tight.step({0,0,0.6},0.01,0);
  assert(output.vx==0.6&&output.mode=="tracking"&&output.yaw<0);
  // Accepted angular error determines speed, including an existing alignment.
  for(double degrees:{0.0,10.0,20.0,29.0,30.0}){
    Tracker mapped;
    assert(mapped.setPath(line,{3,0,0},false));
    output=mapped.step({0,0,degrees*g1_se2::pi/180},0.01,0);
    const double expected=1.0-0.4*std::clamp((degrees-10.0)/20.0,0.0,1.0);
    assert(output.mode=="tracking"&&std::abs(output.vx-expected)<1e-9);
  }
  Tracker handoff;
  assert(handoff.setPath(line,{3,0,0},false));
  output=handoff.step({0,0,g1_se2::pi},0.01,0);
  assert(output.mode=="aligning"&&output.vx==0);
  output=handoff.step({0,0,20*g1_se2::pi/180},0.01,0.9);
  assert(output.mode=="tracking"&&std::abs(output.vx-0.8)<1e-9);
  Tracker stationary;
  assert(stationary.setPath({{0,0}}, {0,0,g1_se2::pi/2},false));
  output=stationary.step({0,0,0},0.01,0);
  assert(output.terminal&&output.vx==0&&output.yaw>0&&!output.replan);
  Tracker short_path;
  assert(short_path.setPath({{0,0}}, {2,0,0},false));
  output=short_path.step({0,0,0},0.01,0);
  assert(output.vx==0&&output.replan&&output.reason=="short_path_outside_goal");
  Tracker antipodal;
  assert(antipodal.setPath({{0,0},{-2,0}}, {-2,0,0},false));
  for(int i=0;i<50;++i){
    output=antipodal.step({0,0,i%2?-1e-5:1e-5},0.01,0);
    assert(output.vx==0&&output.yaw>0&&output.mode=="aligning");
  }
  Tracker terminal_antipodal;
  assert(terminal_antipodal.setPath({{0,0}}, {0,0,g1_se2::pi},false));
  for(int i=0;i<50;++i){
    output=terminal_antipodal.step({0,0,i%2?-1e-5:1e-5},0.01,0);
    assert(output.vx==0&&output.yaw>0&&output.mode=="terminal");
  }
}
