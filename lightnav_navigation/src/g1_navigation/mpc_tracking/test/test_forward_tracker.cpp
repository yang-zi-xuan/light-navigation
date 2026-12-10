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

// A first-order actuator lets the measured body continue moving after a new
// command is issued. It is intentionally slower than the controller's nominal
// response and crosses +/-pi in the pivot cases.
struct LaggedBody {
  Pose pose{};
  BodyTwist measured{};
  void advance(const Output &command, double dt) {
    const double blend = -std::expm1(-dt / 0.25);
    measured.vx += blend * (command.vx - measured.vx);
    measured.vy += blend * (command.vy - measured.vy);
    measured.yaw_rate += blend * (command.yaw_rate - measured.yaw_rate);
    const double yaw_step = measured.yaw_rate * dt;
    const double middle = pose.yaw + 0.5 * yaw_step;
    pose.x += dt * (std::cos(middle)*measured.vx - std::sin(middle)*measured.vy);
    pose.y += dt * (std::sin(middle)*measured.vx + std::cos(middle)*measured.vy);
    pose.yaw = wrap(pose.yaw + yaw_step);
  }
};

static void assertSlew(const Output &previous, const Output &command, double dt) {
  assert(std::hypot(command.vx,command.vy) <= kDefaultPlanarSpeed + 1e-9);
  assert(std::abs(command.yaw_rate) <= kDefaultYawRate + 1e-9);
  assert(std::hypot(command.vx-previous.vx,command.vy-previous.vy) <= 1.6*dt + 1e-9);
  assert(std::abs(command.yaw_rate-previous.yaw_rate) <= 2.4*dt + 1e-9);
}

static void checkClosedLoop(Pose relative_goal, Pose initial = {}) {
  const double dt = 0.1;
  Tracker tracker;
  LaggedBody body{initial};
  Output previous;
  const Pose world_goal = toWorld(initial,relative_goal);
  const auto path = line(relative_goal.x,relative_goal.y,relative_goal.yaw);
  for (int tick=0; tick<120; ++tick) {
    // Exercise delayed rolling replacements of the same geometric reference.
    if (tick%7==0) assert(tracker.setPath(path,initial,dt));
    const Output command = tracker.step(body.pose,dt,body.measured);
    assertSlew(previous,command,dt);
    if (command.finished) {
      assert(distance(body.pose,world_goal) <= 0.035 + 1e-9);
      assert(std::abs(wrap(body.pose.yaw-world_goal.yaw)) <= 4*kPi/180 + 1e-9);
      return;
    }
    if (relative_goal.x==0 && relative_goal.y==0) {
      assert(std::hypot(command.vx,command.vy) < 1e-9);
      assert(distance(body.pose,initial) < 1e-9);
    }
    if (relative_goal.yaw==0 && (relative_goal.x==0 || relative_goal.y==0))
      assert(std::abs(command.yaw_rate) < 1e-9);
    previous=command;
    body.advance(command,dt);
  }
  assert(false && "fixed goal did not converge with delayed actuator response");
}

static void checkReplacementAfterTurn() {
  const double dt=0.1;
  Tracker tracker;
  LaggedBody body;
  assert(tracker.setPath(line(0,0,0.95),{},dt));
  Output previous;
  for (int i=0;i<5;++i) {
    previous=tracker.step(body.pose,dt,body.measured);
    body.advance(previous,dt);
  }
  assert(previous.yaw_rate>0 && body.measured.yaw_rate>0);
  assert(tracker.setPath(line(0,0,-0.65),{},dt));
  bool reversed=false;
  for (int tick=0;tick<100;++tick) {
    const auto command=tracker.step(body.pose,dt,body.measured);
    assertSlew(previous,command,dt);
    if(command.finished) {
      assert(reversed && std::abs(wrap(body.pose.yaw+0.65))<4*kPi/180);
      return;
    }
    assert(std::hypot(command.vx,command.vy)<1e-9);
    if (command.yaw_rate < -0.05) reversed=true;
    previous=command;
    body.advance(command,dt);
  }
  assert(false && "replacement turn did not settle");
}

static void checkOrderedReversal(bool pivot) {
  const double dt=0.1;
  std::vector<Pose> path;
  for (int i=1;i<=10;++i) {
    const double fraction=std::min(i,10-i) / 5.0;
    path.push_back(pivot ? Pose{0,0,2.5*fraction} : Pose{fraction,0,0});
  }
  Tracker tracker;
  assert(tracker.setPath(path,{},dt));
  LaggedBody body;
  Output previous;
  double furthest=0;
  for (int tick=0;tick<150;++tick) {
    const auto command=tracker.step(body.pose,dt,body.measured);
    assertSlew(previous,command,dt);
    furthest=std::max(furthest,pivot ? body.pose.yaw : body.pose.x);
    if (command.finished) {
      assert(furthest >= 0.9 * (pivot ? 2.5 : 1.0));
      assert(distance(body.pose,{}) <= 0.035 + 1e-9);
      assert(std::abs(body.pose.yaw) <= 4*kPi/180 + 1e-9);
      return;
    }
    if (pivot) assert(std::hypot(command.vx,command.vy)<1e-9);
    previous=command;
    body.advance(command,dt);
  }
  assert(false && "ordered out-and-back reference did not finish");
}

static void checkSettledGoal(Tracker &tracker, Pose goal) {
  for (int tick=0;tick<40;++tick) {
    if (tracker.step(goal,0.1,BodyTwist{}).finished) return;
  }
  assert(false && "stationary measured goal never acknowledged");
}

static void checkMeasuredYawDamping(double sign) {
  // Same pose and same remaining turn, but one body is already rotating fast
  // enough to pass its goal and the other is rotating away from it.
  Tracker toward, away;
  const auto path=line(0,0,sign*0.4);
  assert(toward.setPath(path,{},0.1) && away.setPath(path,{},0.1));
  const Pose body{0,0,sign*0.30};
  auto brake=toward.step(body,0.1,BodyTwist{0,0,sign*1.5});
  auto recover=away.step(body,0.1,BodyTwist{0,0,-sign*1.5});
  assert(std::abs(brake.progress-recover.progress)<1e-9);
  assert(sign*brake.yaw_rate<0 && sign*recover.yaw_rate>0);
}

static void checkTravelDirection(double sign) {
  const double dt=0.1;
  Tracker t;
  // A forward reference, captured when the body faced sideways relative to
  // its current pose. It should turn toward that route instead of sidestepping.
  const Pose capture{0,0,sign*kPi/2};
  const auto path=line(1,0);
  LaggedBody body;
  Output previous;
  double peak_forward=0;
  for (int tick=0;tick<110;++tick) {
    if (tick%9==0) assert(t.setPath(path,capture,dt));
    const auto command=t.step(body.pose,dt,body.measured);
    assertSlew(previous,command,dt);
    if (tick==0) {
      assert(command.lateral_intent < 1e-6 && std::abs(command.steering_yaw-capture.yaw)<1e-6);
      assert(sign*command.yaw_rate>0 && std::hypot(command.vx,command.vy)<1e-6);
    }
    if (distance(body.pose,toWorld(capture,path.back()))>.4) assert(std::abs(command.vy)<0.18);
    peak_forward=std::max(peak_forward,command.vx);
    if (command.finished) {
      assert(peak_forward>.4);
      assert(distance(body.pose,toWorld(capture,path.back()))<.035);
      return;
    }
    previous=command;
    body.advance(command,dt);
  }
  assert(false && "forward goal behind a large initial heading error did not converge");
}

static void checkTravelIntents(double sign) {
  Tracker t;
  const double dt=0.1;
  // Ordinary oblique travel points the body into the route. A fixed-heading
  // lateral route keeps the same body yaw and receives full sideways velocity.
  assert(t.setPath(line(1,sign*0.65),{},dt));
  auto out=t.step({},dt,BodyTwist{});
  assert(out.lateral_intent<1e-6 && sign*out.steering_yaw>.45 && sign*out.yaw_rate>.1);
  assert(out.vx>0 && std::abs(out.vy)<0.12*out.vx);
  t.clear();
  assert(t.setPath(line(.025,sign*.9),{},dt));
  for (int i=0;i<6;++i) out=t.step({},dt,BodyTwist{});
  assert(out.lateral_intent>.99 && std::abs(out.steering_yaw)<1e-6);
  assert(sign*out.vy>.6 && std::abs(out.vx)<.04);

  // An explicit pivot preceding an opposite oblique translation must not
  // vanish when that later translation first enters the preview window.
  std::vector<Pose> pivot;
  for (int i=1;i<=3;++i) pivot.push_back({0,0,sign*.2*i});
  for (int i=1;i<=7;++i) pivot.push_back({.12*i,-sign*.14*i,sign*(.6-.15*i)});
  t.clear();
  assert(t.setPath(pivot,{},dt));
  out=t.step({},dt,BodyTwist{});
  assert(out.vx==0 && out.vy==0 && sign*out.yaw_rate>0 && std::abs(out.steering_yaw-sign*.6)<1e-8);
}

// Reproduce a forward rolling horizon overtaken during inference. The body
// can already be past it when installed, or pass it before the following tick.
static void checkHorizonOverrun(bool replace_after_crossing) {
  const double dt = 0.1;
  Tracker tracker;
  const Pose body{1.72, -0.16, 0.02};
  const auto old_path = line(2.8, 0.0);
  const auto new_path = line(1.51, 0.0);
  assert(tracker.setPath(old_path, {}, dt));
  Output previous;
  for (int i=0; i<4; ++i) previous = tracker.step({0.40 + i*0.10, 0, 0}, dt, BodyTwist{0.9,0,0});
  assert(previous.vx > 0.5);
  assert(tracker.setPath(new_path, {}, dt));
  if (!replace_after_crossing) {
    auto next = tracker.step({1.47,-0.05,0.01}, dt, BodyTwist{1.1,0,0});
    assertSlew(previous, next, dt);
    assert(next.vx >= 0);
    previous = next;
  }
  const auto braking = tracker.step(body,dt,BodyTwist{1.1,0,0});
  assertSlew(previous,braking,dt);
  assert(braking.progress == 10 && braking.vx >= 0 && braking.vx < previous.vx);
  assert(std::abs(braking.yaw_rate)<=std::abs(previous.yaw_rate)+1e-9);
  assert(std::abs(braking.vy)<=std::abs(previous.vy)+1e-9);
  if (replace_after_crossing) {
    // A fresh horizon arrives while the previous one is braking.
    assert(tracker.setPath(new_path, body, dt));
    const auto resumed = tracker.step(body, dt, BodyTwist{0.5,0,0});
    assertSlew(braking,resumed,dt);
    assert(resumed.vx > braking.vx);
  } else {
    previous = braking;
    for (int i=0; i<10 && !previous.finished; ++i) {
      const auto next = tracker.step(body,dt,BodyTwist{});
      assertSlew(previous,next,dt);
      assert(next.vx >= 0 && std::abs(next.vy)<=std::abs(previous.vy)+1e-9);
      assert(std::abs(next.yaw_rate)<=std::abs(previous.yaw_rate)+1e-9);
      assert(next.vx < previous.vx || next.finished);
      previous = next;
    }
    assert(previous.finished && !tracker.hasPath());
  }
}

static void checkOffsetPivot(bool after_translation) {
  Tracker tracker;
  auto path = line(0,0,1.1);
  if (after_translation) {
    for (int i=0; i<10; ++i) {
      const int moving = std::min(i+1,5);
      path[i] = {moving*0.12,0,(i+1-moving)*0.22};
    }
  }
  assert(tracker.setPath(path,{},0.1));
  LaggedBody body{{after_translation ? 0.9 : 0.3, -0.12, 0}};
  const auto start=body.pose;
  for (int tick=0; tick<70; ++tick) {
    auto out=tracker.step(body.pose,0.1,body.measured);
    assert(out.vx==0 && out.vy==0);
    if (tick==0) assert(out.yaw_rate>0);
    if (out.finished) {
      assert(distance(start,body.pose)==0 && std::abs(body.pose.yaw-1.1)<4*kPi/180);
      return;
    }
    body.advance(out,0.1);
  }
  assert(false && "offset pivot did not settle");
}

// Feed a series of ten-waypoint plans from actual exposure poses and then
// stop feeding them. Record the steady-state peak command before the final
// plan expires. The simulated plant tracks commands with a first-order lag.
static double rollingCruisePeak(double length, int frame_delay, int update_interval) {
  constexpr double dt=0.1;
  constexpr int last_update=160;
  Tracker tracker;
  LaggedBody body;
  Output previous;
  std::vector<Pose> history;
  Pose goal;
  double peak=0;
  for (int tick=0; tick<230; ++tick) {
    history.push_back(body.pose);
    if (tick%update_interval==0 && tick<=last_update) {
      const Pose capture=history[std::max(0,tick-frame_delay)];
      assert(tracker.setPath(line(length,0),capture,dt));
      goal=toWorld(capture,{length,0,0});
    }
    const Output command=tracker.step(body.pose,dt,body.measured);
    assertSlew(previous,command,dt);
    assert(command.vx>=0 && std::abs(command.vy)<1e-9 && std::abs(command.yaw_rate)<1e-9);
    if (tick>=30 && tick<=last_update) peak=std::max(peak,command.vx);
    if (tick>last_update && command.finished) {
      assert(distance(body.pose,goal)<=0.035 && !tracker.hasPath());
      return peak;
    }
    previous=command;
    body.advance(command,dt);
  }
  assert(false && "lost model stream must settle at its last confirmed point");
  return 0;
}

// Replay a 0.65 m/s approach to the final half metre of a 1.5 m reference.
// The rolling horizon has room for the handset command on a straight approach
// and a moderate turn. A late replacement must still stop at the final plane.
static void checkRollingApproach(double heading, double minimum_forward) {
  Tracker tracker(1.11803398875,2.0);
  assert(tracker.setPath(line(1.5,0),{},0.1));
  const BodyTwist measured{0.65*std::cos(heading), -0.65*std::sin(heading), 0};
  for (int tick=0; tick<20; ++tick) {
    const Pose body{0.30 + 0.065*tick,0,heading};
    const auto command=tracker.step(body,0.1,measured);
    if (tick==10) {
      assert(command.vx>=minimum_forward);
      if (heading>0) assert(command.yaw_rate<0);
    }
    if (tick==19) assert(std::abs(command.vx)<1e-9 && std::abs(command.vy)<1e-9);
  }
}

static void checkConfiguredLimits(double linear_limit, double angular_limit) {
  Tracker tracker(linear_limit,angular_limit);
  assert(tracker.setPath(line(10,0),{},0.1));
  Output command;
  for (int tick=0; tick<30; ++tick) command=tracker.step({},0.1);
  assert(std::abs(command.vx-linear_limit)<1e-8 && std::abs(command.vy)<1e-8);
  tracker.clear();
  assert(tracker.setPath(line(0,0,3.1),{},0.01));
  for (int tick=0; tick<30; ++tick) command=tracker.step({},0.1);
  assert(std::abs(command.yaw_rate-angular_limit)<1e-8);
}

int main() {
  checkRollingApproach(0.0,0.9);
  checkRollingApproach(0.48,0.85);
  checkConfiguredLimits(0.45,0.55);
  checkConfiguredLimits(1.4,2.0);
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
  checkSettledGoal(t,{3,2.8,kPi/2});

  for (double sign : {-1.0,1.0}) {
    checkTravelDirection(sign);
    checkTravelIntents(sign);
    t.clear();
    assert(t.setPath(line(0,0,sign*30*kPi/180),{},0.1));
    out=t.step({0,0,sign*20*kPi/180},0.1);
    assert(out.vx==0 && out.vy==0 && sign*out.yaw_rate>0);
    assert(std::abs(out.heading_error-sign*10*kPi/180)<1e-9);
    checkSettledGoal(t,{0,0,sign*30*kPi/180});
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
    assert(std::hypot(out.vx,out.vy)<=kDefaultPlanarSpeed+1e-10);
    assert(out.vx>0 && out.yaw_rate>0);
  }
  t.clear();assert(t.setPath(line(-0.5,0),{},0.1));
  out=t.step({},0.1);assert(out.vx<0 && out.vy==0 && out.yaw_rate==0);
  t.clear();assert(t.setPath(line(1.0,0),{},0.1));
  out=t.step({0.845,0,0},0.1,BodyTwist{0.5,0,0});
  assert(std::abs(out.progress-8.45)<1e-8 && out.vx>0);

  for (double sign : {-1.0,1.0}) {
    checkMeasuredYawDamping(sign);
    checkClosedLoop({0,0,sign*0.9},{0.4,-1,sign*2.9});
    checkClosedLoop({0,sign*0.7,0});
    checkClosedLoop({0.9,sign*0.4,0},{1,2,1.1});
  }
  checkClosedLoop({-0.8,0,0});
  checkReplacementAfterTurn();
  checkOrderedReversal(false);
  checkOrderedReversal(true);
  checkHorizonOverrun(true);
  checkHorizonOverrun(false);
  checkOffsetPivot(false);
  checkOffsetPivot(true);
  // With 0.6 s old images and a reply every 0.8 s, a sustained straight
  // reference can reach the handset's 1 m/s forward command. Closely spaced
  // waypoints at the same frame rate still select a slower gait.
  assert(rollingCruisePeak(1.5,6,8)>=1.0-1e-8);
  assert(rollingCruisePeak(0.35,6,8)<0.60);
  // Late model replies preserve finite-end braking and never request reverse.
  rollingCruisePeak(1.5,14,11);
  std::cout<<"Capture interpolation, rolling handoff, pivot, lateral, reverse and lagged closed loops passed\n";
  return 0;
}
