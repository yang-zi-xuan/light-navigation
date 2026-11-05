#include "gcopter/dynamic_obstacle_tracker.hpp"
#include "gcopter/dynamic_obstacles.hpp"
#include <chrono>
#include <cstdlib>
#include <iostream>

namespace {
int checks=0;
void check(bool ok,const char *what) {
  ++checks;if(!ok){std::cerr<<"FAIL "<<what<<'\n';std::exit(1);}
}
std::vector<g1_dynamic::Point> cluster(double x,double y) {
  return {{x-.1,y-.1},{x+.1,y-.1},{x-.1,y+.1},{x+.1,y+.1}};
}
bool near(double a,double b,double eps=1e-7){return std::abs(a-b)<eps;}
}
int main() {
  using namespace g1_dynamic;
  Tracker crossing;Snapshot s;
  std::uint64_t id=0;
  for(int i=0;i<8;++i) {
    double t=10+.1*i;s=crossing.observe(cluster(3,-1+.1*i),t,t,100+.1*i,{});
    check(s.valid&&s.obstacles.size()==1,"crossing stays one cluster");
    if(i==0)id=s.obstacles[0].id;
    check(s.obstacles[0].id==id,"crossing preserves identity");
  }
  check(near(s.obstacles[0].velocity.x,0)&&near(s.obstacles[0].velocity.y,1),"crossing velocity");
  check(s.obstacles[0].velocity_uncertainty<1,"temporal baseline reduces velocity uncertainty");
  const double uncertainty=s.obstacles[0].uncertainty_radius;
  s=crossing.observe({},10.9,10.9,100.9,{});
  check(s.valid&&s.obstacles.size()==1,"empty observation retains short missed track");
  check(near(s.obstacles[0].center.y,-.1)&&s.obstacles[0].uncertainty_radius>uncertainty,"miss extrapolates and inflates");
  s=crossing.observe({},11.4,11.4,101.4,{});
  check(s.valid&&s.obstacles.empty(),"fresh empty observations expire missed tracks");
  check(!crossing.poll(12,102).valid,"stream loss invalidates even last array empty");
  check(near(crossing.snapshot().stamp,11.4),"staleness does not refresh observation stamp");

  Tracker approaching;
  for(int i=0;i<8;++i){double t=20+.1*i;s=approaching.observe(cluster(4-.2*i,0),t,t,t,{});}
  check(near(s.obstacles[0].velocity.x,-2)&&near(s.obstacles[0].velocity.y,0),"head-on velocity");
  Tracker stationary;
  for(int i=0;i<8;++i){double t=30+.1*i;s=stationary.observe(cluster(2,2),t,t,t,{});}
  check(s.valid&&s.obstacles.size()==1&&near(s.obstacles[0].velocity.x,0)&&near(s.obstacles[0].velocity.y,0),"stationary objects retained");
  check(s.obstacles[0].radius>=std::sqrt(.02),"radius encloses full cluster");
  s=stationary.observe(cluster(8,8),30.7,30.8,30.8,{});
  check(s.valid&&near(s.obstacles[0].center.x,2),"duplicate ignored without changing geometry");
  check(!stationary.observe(cluster(2,2),30.6,30.9,30.9,{}).valid,"reordered rejected");
  check(stationary.observe(cluster(2,2),31,31,31,{}).valid,"new observation recovers");
  check(!stationary.poll(1,32).valid,"ROS clock reset invalidates");
  check(stationary.observe(cluster(2,2),1.1,1.1,32.1,{}).valid,"new epoch reestablishes history");

  Tracker empty;check(empty.observe({},1,1,1,{}).valid,"explicit initial empty observation valid");
  check(!empty.poll(1.1,2).valid,"steady stale while ROS frozen");
  Tracker cached;cached.observe({},1,1,1,{});
  check(cached.observe({},1,1.4,1.4,{}).valid,"duplicate cache stays valid during original lease");
  check(!cached.observe({},1,1.6,1.6,{}).valid,"duplicate cache never extends lease");
  Tracker no_data;check(!no_data.poll(1,1).valid,"absence of observations invalid");
  check(!no_data.observe({},0,1,1,{}).valid,"zero source stamp rejected");
  check(!no_data.observe({},2,1,1,{}).valid,"future observation rejected");
  check(!no_data.observe({},.1,1,1,{}).valid,"stale observation rejected");

  Config cap;cap.max_tracks=1;Tracker crowded(cap);
  check(!crowded.observe({{1,1},{3,3}},1,1,1,{}).valid,"cluster overflow fails closed");
  cap.max_tracks=2;cap.max_cells=1;Tracker voxels(cap);
  check(!voxels.observe({{1,1},{3,3}},1,1,1,{}).valid,"voxel overflow fails closed");
  cap.max_cells=10;cap.max_points=1;Tracker point_cap(cap);
  check(!point_cap.observe({{1,1},{3,3}},1,1,1,{}).valid,"point overflow fails closed");
  Tracker malformed;
  check(!malformed.observe({{std::numeric_limits<double>::quiet_NaN(),1}},1,1,1,{}).valid,"NaN fails closed");
  Tracker singleton;s=singleton.observe({{1,1}},1,1,1,{});
  check(s.valid&&s.obstacles.size()==1&&s.obstacles[0].radius>0,"single point is occupied");
  check(near(s.obstacles[0].velocity_uncertainty,3),"unassociated object carries unknown speed");
  Tracker unassociated;unassociated.observe({{1,1}},1,1,1,{});
  s=unassociated.observe({{4,1}},1.1,1.1,1.1,{});
  check(s.valid&&s.obstacles.size()==2,"unassociated new object and missed old both retained");

  Tracker ambiguous;
  s=ambiguous.observe({{1,0},{1,.7}},1,1,1,{});
  check(s.obstacles.size()==2,"two separated tracks");
  s=ambiguous.observe({{1,.2},{1,.5}},1.2,1.2,1.2,{});
  check(s.valid&&!s.obstacles.empty(),"ambiguous merge remains occupied");
  for(const auto &o:s.obstacles)check(o.velocity_uncertainty>=.5,"ambiguity uncertainty retained");

  // Dense grid exercises the configured bounded cluster traversal, not robot simulation.
  std::vector<Point> dense;
  for(int x=0;x<20;++x)for(int y=0;y<60;++y)dense.push_back({.15*x-1.5,.15*y-4.5});
  Tracker bounded;const auto start=std::chrono::steady_clock::now();
  s=bounded.observe(dense,1,1,1,{});
  const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
  check(s.valid&&s.obstacles.size()>1,"dense occupied surface is split without truncation");
  for(const auto &p:dense) {
    bool covered=false;for(const auto &o:s.obstacles)
      if(std::hypot(p.x-o.center.x,p.y-o.center.y)+.15/std::sqrt(2.0)<=o.radius+1e-8)covered=true;
    check(covered,"surface partition covers every occupied cell");
  }
  auto sceneFrom=[](const Snapshot &snapshot) {
    g1_se2::DynamicScene result;result.horizon=2;
    for(const auto &o:snapshot.obstacles)result.obstacles.push_back({o.id,o.center.x,o.center.y,
      o.velocity.x,o.velocity.y,o.radius,o.uncertainty_radius,o.velocity_uncertainty});
    return result;
  };
  std::vector<Point> walls;
  for(int x=-20;x<=40;++x) {walls.push_back({.15*x,-1.5});walls.push_back({.15*x,1.5});}
  Tracker corridor;auto initial=corridor.observe(walls,1,1,1,{});
  check(initial.valid&&!sceneFrom(initial).segmentSafe({0,0,0},{1.6,0,0},0,2,.6),"new unclassified walls retain conservative motion envelope");
  for(int i=1;i<=8;++i){double t=1+.1*i;s=corridor.observe(walls,t,t,t,{.01*i,0});}
  check(s.valid&&sceneFrom(s).segmentSafe({0,0,0},{1.6,0,0},0,2,.6),"stable parallel walls leave corridor open");
  for(const auto &o:s.obstacles)check(o.radius<=.6+1e-8&&o.velocity_uncertainty<=.05+1e-8,"static fragments have bounded nominal uncertainty");
  std::vector<Point> corner;
  for(int i=0;i<=40;++i){corner.push_back({-1.5,.15*i-1.5});corner.push_back({.15*i-1.5,-1.5});}
  Tracker lwall;
  for(int i=0;i<9;++i){double t=1+.1*i;s=lwall.observe(corner,t,t,t,{});}
  check(s.valid&&sceneFrom(s).segmentSafe({0,0,0},{1.6,0,0},0,2,.6),"stable L-shaped wall does not fill its empty interior");
  std::cout<<checks<<" checks passed; 1200-point dense clustering "<<ms<<" ms\n";
}
