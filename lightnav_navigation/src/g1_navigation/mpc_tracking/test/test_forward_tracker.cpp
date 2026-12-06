#include "mpc_tracking/forward_tracker.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace g1_forward;

static std::vector<Pose> line(double x,double y,double yaw=0) {
  std::vector<Pose> points;
  for(int i=1;i<=10;++i) points.push_back({x*i/10,y*i/10,yaw*i/10});
  return points;
}
int main() {
  OdomHistory h;
  h.push(1000000000,{1,4,179*kPi/180});
  h.push(1100000000,{1.1,4,-179*kPi/180});
  auto mid=h.at(1050000000);
  assert(mid && std::abs(mid->x-1.05)<1e-7 && std::abs(std::abs(mid->yaw)-kPi)<1e-7);
  assert(!h.at(500000000));
  assert(!h.at(1200000000));
  assert(h.push(1200000000,{5,4,0})==OdomHistory::Update::Reset);
  assert(!h.at(1050000000));
  assert(!h.fresh(1950000000));

  Tracker t;
  assert(!t.setPath({}, {},0.1));
  assert(t.setPath(line(0.6,0),{3,2,kPi/2},0.1));
  auto goal=t.path().back();
  assert(std::abs(goal.x-3)<1e-9 && std::abs(goal.y-2.6)<1e-9);
  auto out=t.step({3,2.2,kPi/2},0.1);
  assert(out.vx>0 && std::abs(out.vy)<1e-8 && std::abs(out.yaw_rate)<1e-8);
  const double vx=out.vx;
  assert(t.setPath(line(0.8,0),{3,2,kPi/2},0.1));
  out=t.step({3,2.2,kPi/2},0.1);
  assert(out.vx>=vx);
  assert(t.step({3,2.8,kPi/2},0.1).finished);

  for (double sign : {-1.0,1.0}) {
    t.clear();
    assert(t.setPath(line(0,0,sign*30*kPi/180),{},0.1));
    out=t.step({0,0,sign*20*kPi/180},0.1);
    assert(out.vx==0 && out.vy==0 && sign*out.yaw_rate>0);
    assert(std::abs(out.heading_error-sign*10*kPi/180)<1e-9);
    assert(t.step({0,0,sign*30*kPi/180},0.1).finished);
    t.clear();
    assert(t.setPath(line(0,sign*0.4),{},0.1));
    out=t.step({},0.1);
    assert(out.vx<1e-8 && out.vy*sign>0 && std::abs(out.yaw_rate)<1e-8);
    t.clear();
    assert(t.setPath(line(2,0),{},0.1));
    out=t.step({0.4,sign*0.04,0},0.1);
    assert(out.vy*sign<0);
  }
  t.clear();assert(t.setPath(line(2,0.35,0.30),{},0.1));
  for(int i=0;i<12;++i) {
    out=t.step({},0.1);
    assert(std::hypot(out.vx,out.vy)<=kPlanarSpeed+1e-10);
    assert(out.vx>0 && out.yaw_rate>0);
  }
  t.clear();assert(t.setPath(line(-0.5,0),{},0.1));
  out=t.step({},0.1);assert(out.vx==0 && out.vy==0 && out.yaw_rate!=0);
  std::cout<<"capture interpolation, feedback, projection, rolling replace, arc, side-step and pivot passed\n";
}
