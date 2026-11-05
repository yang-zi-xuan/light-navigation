#pragma once

#include "gcopter/se2_geometry.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace g1_forward {
using g1_se2::Pose;
using g1_se2::wrap;
struct Config {
  // Tracker request values are independent of the downstream joystick scales.
  double speed_min{0.6}, speed_max{1.0}, yaw_max{0.8}, yaw_rate_limit{2.4};
  double stop_radius{0.4}, yaw_tolerance{15*g1_se2::pi/180}, final_kp{0.8}, final_yaw_max{0.35};
  double lookahead_base{0.60}, lookahead_speed{0.4}, lookahead_curvature{0.3};
  double heading_kp{2.2}, tracking_yaw_gain{1.35};
  double deviation_limit{1.2}, projection_window{2.0};
  double rotate_enter_angle{50*g1_se2::pi/180}, rotate_exit_angle{30*g1_se2::pi/180};
  double full_speed_angle{10*g1_se2::pi/180};
  double rotation_exit_rate{0.35}, min_rotation_command{0.35}, yaw_damping{0.2};
  void validate() const {
    for(double x:{speed_min,speed_max,yaw_max,yaw_rate_limit,stop_radius,yaw_tolerance,
      final_kp,final_yaw_max,lookahead_base,heading_kp,tracking_yaw_gain,
      deviation_limit,projection_window,lookahead_speed,lookahead_curvature,
      full_speed_angle,rotate_enter_angle,
      rotate_exit_angle,rotation_exit_rate,min_rotation_command})
      if(!std::isfinite(x)||x<=0) throw std::invalid_argument("invalid forward controller parameter");
    if(speed_min>speed_max||final_yaw_max>yaw_max||min_rotation_command>yaw_max||yaw_tolerance>g1_se2::pi||
       full_speed_angle>=rotate_exit_angle||rotate_exit_angle>=rotate_enter_angle||rotate_enter_angle>=g1_se2::pi/2||
       !std::isfinite(yaw_damping)||yaw_damping<0)
      throw std::invalid_argument("inconsistent forward controller parameter");
  }
};
struct Point {double x{0},y{0},s{0},heading{0};};
struct Output {double vx{0},yaw{0},progress{0},reference_yaw{0},deviation{0};
  double heading_error{0},curvature{0},speed_limit{0};
  bool terminal{false},replan{false};std::string mode{"stopped"},reason{"no_path"};};

class Tracker {
public:
  explicit Tracker(Config config={}):c_(config){c_.validate();}
  void clear(){path_.clear();progress_=0;terminal_=aligning_=false;last_yaw_=last_vx_=0;
    have_command_=have_pose_=projected_=false;rotation_sign_=1;}
  bool hasPath() const{return !path_.empty();}
  const std::vector<Point>& path() const{return path_;}
  // A replacement for the same goal retains yaw continuity and terminal completion.
  bool setPath(std::vector<Point> path,Pose goal,bool same_goal,bool terminal_yaw=true,bool preserve_command=false){
    if(path.empty()||!g1_se2::finite(goal)) return false;
    for(const auto &p:path)if(!std::isfinite(p.x)||!std::isfinite(p.y))return false;
    path[0].s=0;
    for(size_t i=1;i<path.size();++i){
      const double dx=path[i].x-path[i-1].x,dy=path[i].y-path[i-1].y;
      // Finite coordinates can still overflow arc length or projection products.
      // Reject before replacing the current executable path.
      if(!std::isfinite(dx*dx+dy*dy))return false;
      path[i].s=path[i-1].s+std::hypot(dx,dy);
      if(!std::isfinite(path[i].s))return false;
    }
    // A stationary/very short MINCO is valid for a nearby yaw-only goal.
    for(size_t i=0;i+1<path.size();++i)
      path[i].heading=std::atan2(path[i+1].y-path[i].y,path[i+1].x-path[i].x);
    path.back().heading=path.size()>1?path[path.size()-2].heading:goal.yaw;
    if(!same_goal){progress_=0;terminal_=aligning_=false;
      if(!preserve_command){last_yaw_=last_vx_=0;have_command_=false;}}
    path_=std::move(path);goal_=goal;terminal_yaw_=terminal_yaw;
    // Arc length belongs to this path. Relocate once using the last observed pose.
    projected_=have_pose_;
    progress_=have_pose_?globalProjection(last_pose_):0;
    return true;
  }
  Output step(Pose pose,double dt,
              double measured_yaw_rate=std::numeric_limits<double>::quiet_NaN()){
    Output out;
    if(!hasPath())return out;
    // A fault publishes zero, so recovery must slew from that published value.
    if(!g1_se2::finite(pose)){stop();out.reason="invalid_pose";return out;}
    if(!std::isfinite(dt)||dt<=0){stop();out.reason="invalid_dt";return out;}
    dt=std::min(dt,0.05);
    const double actual_yaw=std::isfinite(measured_yaw_rate)?measured_yaw_rate:last_yaw_;
    last_pose_=pose;have_pose_=true;
    const double goal_distance=g1_se2::distance(pose,goal_);
    if(goal_distance<=c_.stop_radius&&!terminal_){
      terminal_=true;
      const double error=wrap(goal_.yaw-pose.yaw);
      rotation_sign_=std::abs(last_yaw_)>0.02?std::copysign(1.0,last_yaw_):std::copysign(1.0,error);
    }
    if(terminal_){
      out.terminal=true;out.mode="terminal";out.progress=progress_;out.reference_yaw=goal_.yaw;
      if(!terminal_yaw_){out.reason="goal_reached";stop();return out;}
      const double e=wrap(goal_.yaw-pose.yaw);
      out.heading_error=e;
      if(std::abs(e)<=c_.yaw_tolerance&&std::abs(last_yaw_)<=c_.yaw_rate_limit*dt+1e-9&&
         std::abs(actual_yaw)<=c_.rotation_exit_rate){out.reason="goal_reached";stop();return out;}
      const double turn_error=std::abs(e)>g1_se2::pi-0.2?rotation_sign_*std::abs(e):e;
      out.yaw=rotate(turn_error,c_.yaw_tolerance,c_.final_yaw_max,c_.final_kp,actual_yaw,dt);
      out.reason="terminal_alignment";return commit(out);
    }
    if(path_.size()<2){stop();out.replan=true;out.reason="short_path_outside_goal";return out;}
    if(!projected_){progress_=globalProjection(pose);projected_=true;}
    auto p=project(pose);
    if(p.distance>c_.deviation_limit){progress_=globalProjection(pose);p=project(pose);}
    out.deviation=p.distance;out.progress=progress_;
    if(p.distance>c_.deviation_limit){stop();out.replan=true;out.reason="path_deviation";return out;}
    const double path_curvature=std::abs(curvatureAt(progress_));
    const double lookahead=std::max(0.3,c_.lookahead_base+c_.lookahead_speed*last_vx_-
      c_.lookahead_curvature*std::min(1.0,path_curvature));
    const Point ref=at(std::min(path_.back().s,progress_+lookahead));
    const double dx=ref.x-pose.x,dy=ref.y-pose.y,L2=dx*dx+dy*dy;
    if(L2<1e-8){stop();out.replan=true;out.reason="degenerate_carrot";return out;}
    const double body_x=std::cos(pose.yaw)*dx+std::sin(pose.yaw)*dy;
    const double body_y=-std::sin(pose.yaw)*dx+std::cos(pose.yaw)*dy;
    out.reference_yaw=std::atan2(dy,dx);out.heading_error=wrap(out.reference_yaw-pose.yaw);
    out.curvature=2*body_y/L2;
    // Curvature saturation regulates yaw; it must not stop a small-angle turn.
    if(!aligning_&&(body_x<=0||std::abs(out.heading_error)>=c_.rotate_enter_angle)){
      aligning_=true;
      rotation_sign_=std::abs(last_yaw_)>0.02?std::copysign(1.0,last_yaw_):std::copysign(1.0,out.heading_error);
    }
    if(aligning_){
      // Return to moving tracking as soon as the bearing is accepted. The
      // shared yaw slew limiter retains command continuity at the handoff.
      if(std::abs(out.heading_error)<=c_.rotate_exit_angle)aligning_=false;
      else{
        double error=out.heading_error;
        // Preserve the chosen direction across the antipodal atan2 branch.
        if(std::abs(error)>g1_se2::pi-0.2)error=rotation_sign_*std::abs(error);
        out.vx=0;
        out.yaw=rotate(error,c_.full_speed_angle,c_.yaw_max,c_.heading_kp,actual_yaw,dt);
        out.mode="aligning";out.reason="rotate_to_path";
        return commit(out);
      }
    }
    // 10 deg and below: cruise. Between 10 and 30 deg: a linear reduction
    // from cruise to turning speed. No curvature or slew-wait speed override.
    const double fraction=std::clamp((std::abs(out.heading_error)-c_.full_speed_angle)/
      (c_.rotate_exit_angle-c_.full_speed_angle),0.0,1.0);
    const double desired=c_.speed_max-(c_.speed_max-c_.speed_min)*fraction;
    out.speed_limit=desired;
    out.yaw=limitYaw(std::clamp(c_.tracking_yaw_gain*desired*out.curvature,-c_.yaw_max,c_.yaw_max),dt);
    out.vx=desired;out.mode="tracking";
    out.reason=out.vx<c_.speed_max-1e-3?"regulated_tracking":"tracking";
    return commit(out);
  }
  void stop(){last_yaw_=last_vx_=0;have_command_=true;}
private:
  struct Projection{double distance;};
  double globalProjection(const Pose &pose)const{
    double best_score=1e30,best_s=0;
    for(size_t i=0;i+1<path_.size();++i){
      const auto &a=path_[i],&b=path_[i+1];
      const double dx=b.x-a.x,dy=b.y-a.y,den=dx*dx+dy*dy;
      if(den<1e-12)continue;
      const double t=std::clamp(((pose.x-a.x)*dx+(pose.y-a.y)*dy)/den,0.0,1.0);
      const double distance=std::hypot(pose.x-a.x-t*dx,pose.y-a.y-t*dy);
      // Heading resolves nearby branches without overriding a distinctly closer one.
      const double score=distance+0.05*std::abs(wrap(a.heading-pose.yaw));
      if(score<best_score){best_score=score;best_s=a.s+t*(b.s-a.s);}
    }
    return best_s;
  }
  Projection project(const Pose &pose){
    const double previous=progress_;
    double best=1e30,best_s=previous;
    for(size_t i=0;i+1<path_.size();++i){
      const auto &a=path_[i],&b=path_[i+1];
      if(b.s<previous-0.15||a.s>previous+c_.projection_window)continue;
      const double dx=b.x-a.x,dy=b.y-a.y,den=dx*dx+dy*dy;
      if(den<1e-12)continue;
      const double t=std::clamp(((pose.x-a.x)*dx+(pose.y-a.y)*dy)/den,0.0,1.0);
      const double d=std::hypot(pose.x-a.x-t*dx,pose.y-a.y-t*dy);
      if(d<best){best=d;best_s=a.s+t*(b.s-a.s);}
    }
    progress_=std::max(progress_,best_s);
    return {best};
  }
  Point at(double s) const{
    auto it=std::lower_bound(path_.begin(),path_.end(),s,[](const Point&p,double v){return p.s<v;});
    if(it==path_.begin())return *it;
    if(it==path_.end())return path_.back();
    const auto &a=*(it-1),&b=*it;const double t=(s-a.s)/(b.s-a.s);
    return {a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),s,a.heading};
  }
  double curvatureAt(double s) const{
    const double h=0.15;
    const auto a=at(std::max(0.0,s-h)),b=at(std::min(path_.back().s,s+h));
    return wrap(b.heading-a.heading)/std::max(0.05,b.s-a.s);
  }
  double limitYaw(double requested,double dt){
    const double base=have_command_?last_yaw_:0;
    return std::clamp(requested,base-c_.yaw_rate_limit*dt,base+c_.yaw_rate_limit*dt);
  }
  double rotate(double error,double deadzone,double maximum,double gain,double actual,double dt){
    const double remaining=std::max(0.0,std::abs(error)-deadzone);
    const double braking=std::sqrt(2*c_.yaw_rate_limit*remaining);
    // maximum limits the rotation target; an incoming faster yaw decays at
    // yaw_rate_limit, preserving command continuity across terminal entry.
    double target=0;
    if(remaining>0){
      const double sign=std::copysign(1.0,error);
      const double magnitude=std::min(gain*remaining,braking)-c_.yaw_damping*actual*sign;
      // A sustained turn outside angular tolerance must remain executable.
      // The existing slew limit still shapes entry, exit and sign reversal.
      target=sign*std::clamp(magnitude,std::min(c_.min_rotation_command,maximum),maximum);
    }
    return limitYaw(std::clamp(target,-maximum,maximum),dt);
  }
  Output commit(Output out){
    last_vx_=out.vx;last_yaw_=out.yaw;have_command_=true;return out;
  }
  Config c_;std::vector<Point>path_;Pose goal_;
  double progress_{0},last_yaw_{0},last_vx_{0},rotation_sign_{1};Pose last_pose_;
  bool terminal_yaw_{true};
  bool terminal_{false},aligning_{false},projected_{false},have_command_{false},have_pose_{false};
};
} // namespace g1_forward
