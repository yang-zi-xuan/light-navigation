#pragma once

#include "gcopter/se2_geometry.hpp"
#include "gcopter/dynamic_obstacles.hpp"
#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace g1_se2 {
struct Twist { double forward{0}, lateral{0}, yaw{0}; };
struct State { Pose pose; Twist velocity; };
struct Command { double forward{0}, yaw{0}; }; // Lateral command is identically zero.
struct IssuedCommand { double time; Command command; }; // Monotonic publication time, seconds.
struct ControllerConfig {
  double dt{0.1}, timer_interval{0.01}; int horizon{20};
  double tau_forward{0.3}, tau_lateral{0.3}, tau_yaw{0.3}, delay{0};
  double min_forward{0.8}, max_forward{0.8}, max_yaw{0.8};
  double max_acceleration{5}, max_yaw_acceleration{0.6};
  double max_yaw_command_rate{0.6}; // rad/s^2, command slew, distinct from actual response acceleration.
  double stop_radius{0.4}, yaw_tolerance{15*pi/180}, final_yaw_kp{0.8}, final_yaw_max{0.35};
  double radius{0.3}, projection_window{2}, max_path_error{1.3};
  double budget_ms{8}; int search_rounds{3};
  double contour_weight{30}, lag_weight{5}, heading_weight{8}, lateral_weight{4};
  double command_delta_weight{2}, yaw_delta_weight{4}, progress_weight{3};
  double dynamic_model_margin{0.05}, dynamic_avoidance_buffer{1.5}, dynamic_avoidance_weight{100};
  void validate() const {
    const double positive[] = {dt,timer_interval,tau_forward,tau_lateral,tau_yaw,
      min_forward,max_forward,max_yaw,max_acceleration,max_yaw_acceleration,max_yaw_command_rate,
      stop_radius,yaw_tolerance,final_yaw_kp,final_yaw_max,projection_window,max_path_error,budget_ms};
    for (double v:positive) if (!std::isfinite(v)||v<=0) throw std::invalid_argument("invalid SE2 positive parameter");
    const double nonnegative[] = {delay,radius,contour_weight,lag_weight,heading_weight,
      lateral_weight,command_delta_weight,yaw_delta_weight,progress_weight,
      dynamic_model_margin,dynamic_avoidance_buffer,dynamic_avoidance_weight};
    for(double v:nonnegative) if(!std::isfinite(v)||v<0) throw std::invalid_argument("invalid SE2 nonnegative parameter");
    if (dt<0.001 || dt>0.5 || timer_interval<0.001 || timer_interval>0.1 || budget_ms>50 ||
        min_forward>max_forward || horizon<2 || horizon>100 || search_rounds<0 || search_rounds>20 ||
        delay>dt*horizon || yaw_tolerance>pi || final_yaw_max>max_yaw)
      throw std::invalid_argument("inconsistent SE2 configuration");
  }
};
struct ControlResult {
  bool feasible{false}; Command command; std::string reason;
  double cost{std::numeric_limits<double>::infinity()}, seed_cost{std::numeric_limits<double>::infinity()};
  double elapsed_ms{0}, progress{0}; int evaluations{0}, improvements{0};
  bool budget_exhausted{false}, terminal{false}; std::vector<Pose> prediction;
};

// A bounded nonlinear direct-shooting search. Every seed and perturbation is
// evaluated by the same response model, swept-clearance checks and objective.
// Time budgets bound search, not OS scheduling; the measured overrun is reported.
class ResponseController {
public:
  explicit ResponseController(ControllerConfig c={}) : config_(c) {config_.validate();}
  const ControllerConfig &config() const {return config_;}
  bool hasPath() const {return valid_;}
  void invalidate() {valid_=false; warm_.clear();}
  void resetGoal() {invalidate();have_goal_=false;have_identity_=false;terminal_=false;progress_=0;}
  bool setPath(std::uint64_t id, const std::vector<Pose> &points, const Pose &goal) {
    if(points.empty() || points.size()>20000 || !finite(goal)) {invalidate(); return false;}
    for(const auto &p:points) if(!finite(p)) {invalidate();return false;}
    if(distance(points.back(),goal)>config_.stop_radius+1e-6){invalidate();return false;}
    const bool new_goal=!have_goal_ || distance(goal,goal_)>1e-6 || std::abs(wrap(goal.yaw-goal_.yaw))>1e-6;
    if (have_identity_ && id==id_) {
      // A heartbeat refreshes liveness only. Changed geometry must get a new ID.
      if(new_goal||points.size()!=path_.size()){invalidate();return false;}
      for(std::size_t i=0;i<points.size();++i)
        if(distance(points[i],path_[i])>1e-9 || std::abs(wrap(points[i].yaw-path_[i].yaw))>1e-9) {
          invalidate();return false;
        }
      return valid_; // Invalidated identities require a new plan ID to resume.
    }
    goal_=goal; have_goal_=true;
    if(new_goal) terminal_=false;
    path_=points; arc_.assign(points.size(),0);
    for(std::size_t i=1;i<points.size();++i) arc_[i]=arc_[i-1]+distance(points[i-1],points[i]);
    id_=id;have_identity_=true;progress_=0;warm_.clear();valid_=true;
    return true;
  }

  // Exposed for deterministic numerical tests and nominal-model offline playback.
  State advanceResponse(State state, Command input, double dt) const {
    auto response=[dt](double actual,double wanted,double tau,double acceleration) {
      const double increment=(wanted-actual)*(-std::expm1(-dt/tau));
      return actual+std::clamp(increment,-acceleration*dt,acceleration*dt);
    };
    Twist next{response(state.velocity.forward,input.forward,config_.tau_forward,config_.max_acceleration),
      response(state.velocity.lateral,0,config_.tau_lateral,config_.max_acceleration),
      response(state.velocity.yaw,input.yaw,config_.tau_yaw,config_.max_yaw_acceleration)};
    state.pose=advance(state.pose,0.5*(state.velocity.forward+next.forward),
      0.5*(state.velocity.lateral+next.lateral),0.5*(state.velocity.yaw+next.yaw),dt);
    state.velocity=next; return state;
  }

  ControlResult solve(const State &state, const DistanceGrid &map, double now,
                      const std::vector<IssuedCommand> &history, const Pose *measured_pose=nullptr,
                      const DynamicScene *dynamic=nullptr) {
    const auto start=Clock::now(); ControlResult result;
    auto finish=[&](const std::string &reason) {
      result.reason=reason; result.elapsed_ms=milliseconds(start); result.progress=progress_;
      result.terminal=terminal_; return result;
    };
    if(!valid_) return finish("no_valid_path");
    if(!finite(state.pose)||!std::isfinite(state.velocity.forward)||!std::isfinite(state.velocity.lateral)||
       !std::isfinite(state.velocity.yaw)||!std::isfinite(now)) return finish("invalid_state");
    if(!map.valid()||!map.safe(state.pose,config_.radius)) return finish("unsafe_current_pose");
    if(dynamic && !dynamic->valid())return finish("invalid_dynamic_scene");
    if(dynamic && dynamic->horizon+1e-9<config_.dt*config_.horizon)
      return finish("dynamic_prediction_horizon_too_short");
    if(dynamic && !dynamic->safe(state.pose,0,config_.radius+config_.dynamic_model_margin))return finish("dynamic_current_collision");
    if(config_.delay>0 && (history.empty() || history.front().time>now-config_.delay))
      return finish("delay_history_unavailable");
    if(history.size()>20000)return finish("command_history_too_large");
    for(std::size_t i=0;i<history.size();++i) {
      if(!std::isfinite(history[i].time)||history[i].time>now ||
         (i && history[i].time<history[i-1].time) || !validCommand(history[i].command,true))
        return finish("invalid_command_history");
    }
    terminal_=terminal_ || distance(measured_pose?*measured_pose:state.pose,goal_)<config_.stop_radius;
    const auto projection=project(state.pose,progress_);
    if(!terminal_ && projection.error>config_.max_path_error) return finish("path_progress_out_of_bounds");
    progress_=projection.s;
    const Command previous=history.empty()?Command{}:history.back().command;
    const double first_dt=history.empty()?config_.timer_interval:std::max(0.0,now-history.back().time);
    const auto deadline=start+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double,std::milli>(config_.budget_ms));
    Candidate best; best.cost=std::numeric_limits<double>::infinity();
    auto consider=[&](const std::vector<Command> &commands) {
      if(Clock::now()>=deadline) {result.budget_exhausted=true;return;}
      ++result.evaluations;
      // Parameterize each proposed shooting sequence inside its slew envelope.
      // This occurs before rollout and cost evaluation, never after selection.
      auto bounded=commands;double last_yaw=previous.yaw;
      for(std::size_t i=0;i<bounded.size();++i) {
        bounded[i].yaw=boundedYaw(bounded[i].yaw,last_yaw,i==0?first_dt:config_.dt);last_yaw=bounded[i].yaw;
      }
      auto candidate=evaluate(state,map,bounded,now,history,previous,first_dt,deadline,dynamic);
      if(candidate.timeout) result.budget_exhausted=true;
      if(candidate.feasible && candidate.cost<best.cost) {
        if(!best.feasible) result.seed_cost=candidate.cost;
        else ++result.improvements;
        best=std::move(candidate);
      }
    };
    // Receding warm start is interpolated in time, not shifted one prediction
    // step on each 100 Hz callback when prediction dt is 100 ms.
    if(warm_.size()==static_cast<std::size_t>(config_.horizon)) {
      std::vector<Command> shifted(warm_.size());
      const double offset=std::max(0.0,now-warm_time_)/config_.dt;
      for(std::size_t i=0;i<shifted.size();++i) {
        const double at=std::min(static_cast<double>(warm_.size()-1),i+offset);
        const auto a=static_cast<std::size_t>(at), b=std::min(a+1,warm_.size()-1);
        shifted[i]={warm_[a].forward+(at-a)*(warm_[b].forward-warm_[a].forward),
                    warm_[a].yaw+(at-a)*(warm_[b].yaw-warm_[a].yaw)};
      }
      consider(shifted);
    }
    // Geometric seeds include signed path curvature and heading recovery. They
    // are proposals only; no pursuit command bypasses the nonlinear evaluation.
    auto guided=seed(state,previous,first_dt,deadline);
    if(!guided.empty())consider(guided);else result.budget_exhausted=true;
    if(dynamic && !dynamic->obstacles.empty() && !terminal_) {
      // Feasibility seeds include a bounded lateral-offset manoeuvre using
      // forward arcs. Constant-turn seeds alone cannot represent passing an
      // obstacle and recovering heading inside the local path corridor.
      for(double side:{-1.0,1.0}) {
        auto offset_seed=seed(state,previous,first_dt,deadline,side*config_.max_path_error*.9);
        if(!offset_seed.empty())consider(offset_seed);else result.budget_exhausted=true;
      }
    }
    if(!terminal_) for(double yaw:{0.0,-config_.max_yaw,config_.max_yaw})
      consider(std::vector<Command>(config_.horizon,{config_.min_forward,yaw}));
    if(best.feasible && !terminal_) {
      for(int round=0;round<config_.search_rounds && !result.budget_exhausted;++round) {
        const double step=config_.max_yaw/std::pow(2.0,round+1);
        // Block perturbations avoid optimizing an unstructured 40-variable QP
        // at 100 Hz and retain a fixed upper bound on candidate evaluations.
        for(int block=0;block<4 && !result.budget_exhausted;++block) {
          for(double sign:{-1.0,1.0}) {
            auto trial=best.commands;
            for(int i=block*config_.horizon/4;i<(block+1)*config_.horizon/4;++i)
              trial[i].yaw=std::clamp(trial[i].yaw+sign*step,-config_.max_yaw,config_.max_yaw);
            consider(trial);
          }
        }
      }
    }
    if(!best.feasible) {warm_.clear();return finish(result.budget_exhausted?"budget_without_feasible_candidate":
      dynamic?"no_dynamic_safe_candidate":"no_feasible_candidate");}
    result.feasible=true;result.command=best.commands.front();result.cost=best.cost;
    result.prediction=std::move(best.prediction);warm_=std::move(best.commands);warm_time_=now;
    return finish(terminal_?"terminal_alignment":"tracking");
  }
private:
  using Clock=std::chrono::steady_clock;
  struct Projection {double s{0},error{0};};
  struct Candidate {bool feasible{false},timeout{false};double cost{0};
    std::vector<Command> commands; std::vector<Pose> prediction;};
  static double milliseconds(Clock::time_point start) {
    return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
  }
  bool validCommand(Command u,bool allow_zero) const {
    return std::isfinite(u.forward)&&std::isfinite(u.yaw)&&std::abs(u.yaw)<=config_.max_yaw+1e-9 &&
      ((allow_zero&&std::abs(u.forward)<1e-12)||
       (u.forward>=config_.min_forward-1e-9&&u.forward<=config_.max_forward+1e-9));
  }
  Pose sample(double s) const {
    if(path_.size()==1||s>=arc_.back())return path_.back();
    auto it=std::upper_bound(arc_.begin(),arc_.end(),s);
    const auto i=static_cast<std::size_t>(std::max<std::ptrdiff_t>(1,it-arc_.begin()));
    return interpolate(path_[i-1],path_[i],(s-arc_[i-1])/std::max(1e-12,arc_[i]-arc_[i-1]));
  }
  Projection project(const Pose &p,double previous) const {
    double best=std::numeric_limits<double>::infinity(),best_s=previous;
    if(path_.size()==1)return {0,distance(p,path_.front())};
    auto first=std::upper_bound(arc_.begin(),arc_.end(),previous);
    std::size_t i=std::max<std::size_t>(1,first-arc_.begin());
    const double end=std::min(arc_.back(),previous+config_.projection_window);
    for(;i<path_.size() && arc_[i-1]<=end;++i) {
      const double length=arc_[i]-arc_[i-1];if(length<1e-9)continue;
      const double lo=std::max(0.0,(previous-arc_[i-1])/length), hi=std::min(1.0,(end-arc_[i-1])/length);
      const double a=std::clamp(((p.x-path_[i-1].x)*(path_[i].x-path_[i-1].x)+
        (p.y-path_[i-1].y)*(path_[i].y-path_[i-1].y))/(length*length),lo,hi);
      // Projection requires only XY. Avoid yaw interpolation/trigonometry in
      // this innermost loop; candidate heading is evaluated once at the winner.
      const double dx=p.x-path_[i-1].x-a*(path_[i].x-path_[i-1].x);
      const double dy=p.y-path_[i-1].y-a*(path_[i].y-path_[i-1].y);
      const double d=dx*dx+dy*dy;
      if(d<best){best=d;best_s=arc_[i-1]+a*length;}
    }
    if(!std::isfinite(best))return {best_s,distance(p,path_.back())};
    return {best_s,std::sqrt(best)};
  }
  Command terminalCommand(const Pose &p) const {
    const double error=wrap(goal_.yaw-p.yaw);
    return {0,std::abs(error)<=config_.yaw_tolerance?0:
      std::clamp(config_.final_yaw_kp*error,-config_.final_yaw_max,config_.final_yaw_max)};
  }
  double boundedYaw(double desired,double previous,double dt) const {
    const double step=config_.max_yaw_command_rate*dt;
    return std::clamp(desired,std::max(-config_.max_yaw,previous-step),std::min(config_.max_yaw,previous+step));
  }
  std::vector<Command> seed(State state,Command previous,double first_dt,Clock::time_point deadline,double lateral_offset=0) const {
    std::vector<Command> commands;commands.reserve(config_.horizon);double s=progress_;
    bool stopped=terminal_;
    for(int k=0;k<config_.horizon;++k) {
      if(Clock::now()>=deadline)return {};
      stopped=stopped||(k>0&&distance(state.pose,goal_)<config_.stop_radius);
      const auto ref=sample(s),ahead=sample(s+std::max(0.25,config_.min_forward*config_.tau_yaw));
      const double ds=std::max(0.05,distance(ref,ahead));
      const double curvature=wrap(ahead.yaw-ref.yaw)/ds;
      const double cross_track=-std::sin(ref.yaw)*(state.pose.x-ref.x)+std::cos(ref.yaw)*(state.pose.y-ref.y);
      Command u=stopped?terminalCommand(state.pose):Command{config_.min_forward,
        std::clamp(config_.min_forward*curvature+1.5*wrap(ahead.yaw-state.pose.yaw)-1.5*(cross_track-lateral_offset),
          -config_.max_yaw,config_.max_yaw)};
      u.yaw=boundedYaw(u.yaw,previous.yaw,k==0?first_dt:config_.dt);previous=u;
      commands.push_back(u);state=advanceResponse(state,u,config_.dt);s=project(state.pose,s).s;
    }
    return commands;
  }
  Candidate evaluate(State state,const DistanceGrid &map,const std::vector<Command> &proposal,
                     double now,const std::vector<IssuedCommand> &history,Command previous,
                     double first_dt,Clock::time_point deadline,const DynamicScene *dynamic) const {
    Candidate candidate;candidate.commands.reserve(config_.horizon);candidate.prediction.reserve(config_.horizon+1);
    candidate.prediction.push_back(state.pose); double s=progress_;bool stopped=terminal_;
    for(int k=0;k<config_.horizon;++k) {
      if(Clock::now()>=deadline){candidate.timeout=true;return candidate;}
      stopped=stopped||(k>0&&distance(state.pose,goal_)<config_.stop_radius);
      Command u=stopped?terminalCommand(state.pose):proposal[k];
      const double command_dt=k==0?first_dt:config_.dt;
      if(stopped)u.yaw=boundedYaw(u.yaw,previous.yaw,command_dt);
      if(!validCommand(u,stopped))return candidate;
      if(std::abs(u.yaw-previous.yaw)>config_.max_yaw_command_rate*command_dt+1e-9)return candidate;
      candidate.commands.push_back(u);
      // Split integration at actual issued-command timestamps and delayed
      // shooting boundaries. Fractional delays are not rounded to a horizon step.
      double t=k*config_.dt;
      const double end=(k+1)*config_.dt;
      while(t<end-1e-10) {
        if(Clock::now()>=deadline){candidate.timeout=true;return candidate;}
        double next_time=std::min(end,t+0.05);
        const double delayed_time=t-config_.delay;
        Command effective;
        if(delayed_time < -1e-10) {
          bool found=false;
          for(const auto &record:history) {
            if(record.time<=now+delayed_time+1e-10){effective=record.command;found=true;}
            else {next_time=std::min(next_time,record.time-now+config_.delay);break;}
          }
          if(!found)return candidate;
          next_time=std::min(next_time,config_.delay);
        } else {
          const int index=std::min(k,static_cast<int>(std::floor(std::max(0.0,delayed_time)/config_.dt+1e-9)));
          effective=candidate.commands[index];
          next_time=std::min(next_time,(index+1)*config_.dt+config_.delay);
        }
        const double h=next_time-t;
        if(h<=1e-12)return candidate;
        const auto next=advanceResponse(state,effective,h);
        const double curve_margin=std::max(std::hypot(state.velocity.forward,state.velocity.lateral),
          std::hypot(next.velocity.forward,next.velocity.lateral))*
          std::max(std::abs(state.velocity.yaw),std::abs(next.velocity.yaw))*h*h/8;
        if(!map.segmentSafe(state.pose,next.pose,config_.radius+curve_margin))return candidate;
        if(dynamic && !dynamic->segmentSafe(state.pose,next.pose,t,next_time,
            config_.radius+curve_margin+config_.dynamic_model_margin))return candidate;
        state=next;t=next_time;
      }
      const auto projection=project(state.pose,s);s=projection.s;
      if(!stopped&&projection.error>config_.max_path_error)return candidate;
      const auto ref=sample(s);const double dx=state.pose.x-ref.x,dy=state.pose.y-ref.y;
      const double contour=-std::sin(ref.yaw)*dx+std::cos(ref.yaw)*dy;
      const double lag=std::cos(ref.yaw)*dx+std::sin(ref.yaw)*dy;
      const double heading=wrap((stopped?goal_.yaw:ref.yaw)-state.pose.yaw);
      // Once the position stage completes, yaw alignment is a separate fixed
      // feedback phase. Charging its large goal-yaw error against moving
      // candidates would reward missing the stop region to avoid that cost.
      const double tracking_cost=stopped?0:config_.contour_weight*contour*contour+config_.lag_weight*lag*lag+
        config_.heading_weight*heading*heading+config_.lateral_weight*state.velocity.lateral*state.velocity.lateral;
      double dynamic_cost=0;
      if(dynamic)for(const auto &o:dynamic->obstacles) {
        const double at=dynamic->age+(k+1)*config_.dt;
        const double clearance=std::hypot(state.pose.x-o.x-o.vx*at,state.pose.y-o.y-o.vy*at)-
          config_.radius-config_.dynamic_model_margin-o.radius-o.uncertainty-o.velocity_uncertainty*at;
        const double deficit=std::max(0.0,config_.dynamic_avoidance_buffer-clearance);
        dynamic_cost+=config_.dynamic_avoidance_weight*deficit*deficit;
      }
      candidate.cost+=config_.dt*(tracking_cost+dynamic_cost)+
        config_.command_delta_weight*std::pow(u.forward-previous.forward,2)+
        config_.yaw_delta_weight*std::pow(u.yaw-previous.yaw,2);
      previous=u;candidate.prediction.push_back(state.pose);
    }
    candidate.cost-=config_.progress_weight*(s-progress_);
    candidate.feasible=std::isfinite(candidate.cost);return candidate;
  }
  ControllerConfig config_;std::vector<Pose> path_;std::vector<double> arc_;
  std::uint64_t id_{0};Pose goal_;bool valid_{false},have_goal_{false},have_identity_{false},terminal_{false};
  double progress_{0},warm_time_{0};std::vector<Command> warm_;
};
} // namespace g1_se2

