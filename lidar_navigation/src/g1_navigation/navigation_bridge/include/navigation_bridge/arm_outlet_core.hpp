#pragma once
// The arm outlet without DDS: when the arms are taken from the official
// controller and handed back, which trajectories are admitted, and what is
// published on every control tick. The process around it only moves bytes.
//
// rt/arm_sdk carries one blend weight for both arms and the waist together, so
// taking and releasing is always all 17 joints at once. Whatever a client sends,
// this core enforces joint limits, joint speed, continuity with the commanded
// pose and clearance from the robot's own body, and it decides alone what
// happens when something goes wrong:
//   handheld input, pause, cancel      -> slow to a stop and keep holding
//   official controller stops walking  -> hand the arms back at once
//   joint feedback or outlet status lost -> hand the arms back
//   arm not following its command      -> hold where the arm actually is
// A move is "finished" only when the measured joints have reached the last
// waypoint, not when the command has.
#include "navigation_bridge/arm_kinematics.hpp"
#include "navigation_bridge/ipc_protocol.hpp"

#include <cstdint>
#include <deque>

namespace navigation_bridge::arm {

constexpr std::size_t kMaxRecords=256;
constexpr int kReleaseTailTicks=10;      // weight 0 is repeated this often before going silent
constexpr int kTrackingResetLimit=5;     // consecutive holds at the measured pose before giving the arms back
constexpr double kMinRate=0.1;           // slowest approach to the last waypoint, as a share of planned speed

struct Feedback {
  bool seen{false};
  std::int64_t stamp_ns{0};  // monotonic time the last joint state arrived
  Config q{},dq{};
};
// What the outlet knows about the operator and the official controller.
struct Conditions {
  bool takeover{false};        // handheld input seen by this process
  bool status_seen{false};
  std::int64_t status_ns{0};   // monotonic time of the last navigation outlet status
  std::uint32_t flags{0};      // that status's flags (ipc_protocol.hpp)
  std::uint8_t sink{0},controller_state{0};
  int fsm_id{0},fsm_mode{0};
};
struct Output {bool publish{false};double weight{0};Config q{};};

inline std::string compactJson(const Json::Value &value) {
  Json::StreamWriterBuilder builder;builder["indentation"]="";
  return Json::writeString(builder,value);
}

class ArmOutletCore {
public:
  enum class State {Released,Engaging,Holding,Moving,Releasing};

  explicit ArmOutletCore(const Model &model) : model_(model) {}

  // ---- commands -------------------------------------------------------------
  // Take the arms: hold the measured pose and blend the weight in.
  Json::Value engage(const Feedback &feedback,const Conditions &conditions,std::int64_t now) {
    Json::Value result(Json::objectValue);
    std::string error;
    if(state_==State::Releasing)error="arm_releasing";
    else if(state_!=State::Released){result["ok"]=true;result["accepted"]=true;result["already_engaged"]=true;return result;}
    else if(!feedbackFresh(feedback,now))error="joint_state_unavailable";
    else if(!controllerWalking(conditions,now))error="controller_not_ready";
    else if(!(error=blocked(conditions,now)).empty()) {}
    else if(!sane(feedback.q))error="joint_state_invalid";
    if(!error.empty()){result["ok"]=false;result["accepted"]=false;result["error"]=error;return result;}
    q_cmd_=feedback.q;weight_=0;state_=State::Engaging;fault_.clear();
    over_since_=clean_since_=-1;resets_=0;last_tick_=now;
    result["ok"]=true;result["accepted"]=true;
    return result;
  }

  // Hand the arms back. A move of another owner is not interrupted unless forced.
  Json::Value release(const std::string &owner,const std::string &reason,bool force,std::int64_t wall_ns) {
    Json::Value result(Json::objectValue);
    if(state_==State::Released||state_==State::Releasing){result["ok"]=true;result["accepted"]=true;return result;}
    if(state_==State::Moving&&!active_.empty()&&records_.at(active_).owner!=owner&&!force) {
      result["ok"]=false;result["accepted"]=false;result["error"]="arm_move_active";
      result["active_owner"]=records_.at(active_).owner;return result;
    }
    finishActive("cancelled",reason.empty()?"released":reason,wall_ns);
    beginRelease(model_.control().release_s,"");
    result["ok"]=true;result["accepted"]=true;
    return result;
  }

  // request: owner, id, start[14], points[n][14], dt[n].
  Json::Value move(const Json::Value &request,const Feedback &feedback,const Conditions &conditions,
                   std::int64_t now,std::int64_t wall_ns) {
    const std::string id=request["id"].asString(),owner=request["owner"].asString();
    if(id.empty()||owner.empty())return rejection(id,owner,"invalid_request_identity");
    const std::string signature=compactJson(request["points"])+compactJson(request["dt"]);
    auto found=records_.find(id);
    if(found!=records_.end()) {
      if(found->second.tombstone)return found->second.result;
      if(found->second.owner!=owner||found->second.signature!=signature)return rejection(id,owner,"request_id_conflict");
      Json::Value replay=found->second.result;replay["replayed"]=true;return replay;
    }
    Record record;record.owner=owner;record.signature=signature;record.result=base(id,owner);
    record.result["reason"]=request["reason"].asString();
    std::vector<Config> points;std::vector<double> times;
    Json::Value detail(Json::objectValue);
    std::string error;
    if(state_==State::Released||state_==State::Releasing)error="arm_not_engaged";
    else if(state_==State::Engaging)error="arm_engaging";
    else if(state_==State::Moving)error="arm_move_active";
    else if(!controllerWalking(conditions,now))error="controller_not_ready";
    else if(!(error=blocked(conditions,now)).empty()) {}
    else if(!feedbackFresh(feedback,now))error="joint_state_unavailable";
    else error=admit(request,points,times,detail);
    if(!error.empty()) {
      record.result["ok"]=false;record.result["accepted"]=false;record.result["status"]="rejected";
      record.result["error"]=error;
      for(const auto &key:detail.getMemberNames())record.result[key]=detail[key];
      store(id,std::move(record));
      return records_.at(id).result;
    }
    record.result["accepted"]=true;record.result["status"]="executing";
    record.result["points"]=static_cast<Json::UInt>(points.size()-1);
    record.result["duration_s"]=times.back();record.result["started_wall_ns"]=Json::Int64(wall_ns);
    record.result["max_tracking_error_rad"]=0.0;
    store(id,std::move(record));
    points_=std::move(points);times_=std::move(times);
    tau_=0;rate_=0;stopping_=false;settle_since_=-1;active_=id;state_=State::Moving;
    return records_.at(id).result;
  }

  // Owner-scoped stop of the running move. An unknown explicit id is fenced so a
  // late arrival never runs.
  Json::Value cancel(const std::string &owner,const std::string &id,const std::string &reason,std::int64_t wall_ns) {
    Json::Value result(Json::objectValue);result["ok"]=!owner.empty();result["cancelled"]=false;
    result["owner"]=owner;result["id"]=id;
    if(owner.empty()){result["error"]="invalid_owner";return result;}
    if(!id.empty()&&!records_.count(id)) {
      Record record;record.owner=owner;record.tombstone=true;record.result=base(id,owner);
      record.result["ok"]=false;record.result["accepted"]=false;record.result["status"]="cancelled";
      record.result["reason"]="cancelled_before_acceptance";store(id,std::move(record));
      result["reason"]="cancelled_before_acceptance";
    }
    if(!active_.empty()&&(id.empty()||id==active_)&&records_.at(active_).owner==owner) {
      // The receipt is final now; the arm slows to a stop over the next ticks.
      finishActive("cancelled",reason.empty()?"cancelled":reason,wall_ns);
      stopping_=true;result["cancelled"]=true;
    }
    return result;
  }

  Json::Value query(const std::string &id) const {
    auto found=records_.find(id);
    if(found==records_.end()) {
      Json::Value result(Json::objectValue);result["ok"]=false;result["found"]=false;
      result["error"]="request_id_unknown";result["id"]=id;return result;
    }
    Json::Value result=found->second.result;result["found"]=true;
    if(id==active_)result["remaining_s"]=std::max(0.0,times_.back()-tau_);
    return result;
  }

  // Process exit: hand the arms back within the configured ramp.
  void shutdown(std::int64_t wall_ns) {
    if(state_==State::Released||state_==State::Releasing)return;
    finishActive("interrupted","arm_outlet_stopping",wall_ns);
    beginRelease(model_.control().release_s,"");
  }
  // A previous instance died while holding the arms: take them where they are
  // and blend out, instead of leaving the last command in effect.
  bool recover(const Feedback &feedback,std::int64_t now) {
    if(state_!=State::Released||!feedbackFresh(feedback,now)||!sane(feedback.q))return false;
    q_cmd_=feedback.q;weight_=1;last_tick_=now;
    beginRelease(model_.control().release_s,"recovered_after_restart");
    return true;
  }

  // ---- control tick -----------------------------------------------------------
  Output tick(const Feedback &feedback,const Conditions &conditions,std::int64_t now,std::int64_t wall_ns) {
    const double period=1.0/model_.control().rate_hz;
    const double dt=std::min(std::max((now-last_tick_)*1e-9,0.0),2*period);
    last_tick_=now;
    Output out;
    if(state_==State::Released)return out;
    if(state_!=State::Releasing) {
      // Conditions under which the arms must go back to the official controller.
      if(!statusFresh(conditions,now)){finishActive("interrupted","controller_status_lost",wall_ns);beginRelease(model_.control().release_s,"controller_status_lost");}
      else if(!controllerWalking(conditions,now)){finishActive("interrupted","controller_not_ready",wall_ns);beginRelease(model_.control().fast_release_s,"controller_not_ready");}
      else if(!feedback.seen||now-feedback.stamp_ns>ns(model_.control().lowstate_release_s)) {
        finishActive("interrupted","joint_state_lost",wall_ns);beginRelease(model_.control().release_s,"joint_state_lost");
      }
    }
    if(state_==State::Engaging) {
      weight_=std::min(1.0,weight_+dt/model_.control().engage_s);
      if(weight_>=1.0)state_=State::Holding;
    } else if(state_==State::Moving) {
      advance(feedback,conditions,now,wall_ns,dt);
    } else if(state_==State::Releasing) {
      weight_=std::max(0.0,weight_-dt/release_duration_);
      if(weight_<=0.0&&--tail_ticks_<0){state_=State::Released;return out;}
    }
    if(state_==State::Holding||state_==State::Moving)watchTracking(feedback,now,wall_ns);
    out.publish=true;out.weight=weight_;out.q=q_cmd_;
    return out;
  }

  // ---- reporting --------------------------------------------------------------
  Json::Value status(const Feedback &feedback,const Conditions &conditions,std::int64_t now) const {
    Json::Value out(Json::objectValue);
    out["state"]=stateName();out["engaged"]=engaged();out["weight"]=round6(weight_);
    out["end_effector"]=model_.endEffector();
    const std::string hold=blocked(conditions,now);
    out["hold"]=hold.empty()?"none":hold;
    if(!fault_.empty())out["fault"]=fault_;
    Json::Value controller(Json::objectValue);
    controller["walking"]=controllerWalking(conditions,now);
    controller["sink"]=sinkName(conditions.status_seen?conditions.sink:0);
    controller["state"]=controllerStateName(conditions.status_seen?conditions.controller_state:0);
    controller["fsm_id"]=conditions.fsm_id;controller["fsm_mode"]=conditions.fsm_mode;
    controller["status_age_s"]=conditions.status_seen?round6((now-conditions.status_ns)*1e-9):-1.0;
    out["controller"]=controller;
    out["joint_state_age_s"]=feedback.seen?round6((now-feedback.stamp_ns)*1e-9):-1.0;
    if(feedback.seen)out["q"]=array(feedback.q);
    if(state_!=State::Released) {
      out["q_cmd"]=array(q_cmd_);
      if(feedback.seen)out["tracking_error_rad"]=round6(trackingError(feedback));
    }
    out["tracking_resets"]=resets_;
    const std::string id=!active_.empty()?active_:last_;
    if(!id.empty()) {
      Json::Value report(Json::objectValue);const auto &result=records_.at(id).result;
      for(const char *key:{"id","owner","status","reason","duration_s","points","max_tracking_error_rad",
                           "started_wall_ns","ended_wall_ns"})
        if(result.isMember(key))report[key]=result[key];
      report["active"]=!active_.empty();
      if(!active_.empty())report["remaining_s"]=round6(std::max(0.0,times_.back()-tau_));
      out["trajectory"]=report;
    }
    return out;
  }
  State state() const {return state_;}
  bool engaged() const {return state_==State::Engaging||state_==State::Holding||state_==State::Moving;}
  // True while a command of this process may still be in effect on the robot.
  bool holdsArms() const {return state_!=State::Released;}
  const char *stateName() const {
    switch(state_) {
      case State::Released: return "released";
      case State::Engaging: return "engaging";
      case State::Holding: return "holding";
      case State::Moving: return "moving";
      case State::Releasing: return "releasing";
    }
    return "unknown";
  }
  const Config &command() const {return q_cmd_;}
  const std::string &fault() const {return fault_;}

private:
  struct Record {std::string owner,signature;Json::Value result;bool tombstone{false};};
  static std::int64_t ns(double seconds){return static_cast<std::int64_t>(seconds*1e9);}
  static double round6(double value){return std::round(value*1e6)/1e6;}
  static Json::Value array(const Config &q) {
    Json::Value out(Json::arrayValue);for(const double value:q)out.append(round6(value));return out;
  }
  static bool sane(const Config &q) {
    for(const double value:q)if(!std::isfinite(value)||std::abs(value)>6.3)return false;
    return true;
  }
  bool feedbackFresh(const Feedback &feedback,std::int64_t now) const {
    return feedback.seen&&now-feedback.stamp_ns<=ns(model_.control().lowstate_hold_s);
  }
  bool statusFresh(const Conditions &c,std::int64_t now) const {
    return c.status_seen&&now-c.status_ns<=ns(model_.control().status_stale_s);
  }
  // The official controller is the one driven and it is in a walking state.
  bool controllerWalking(const Conditions &c,std::int64_t now) const {
    return statusFresh(c,now)&&c.sink==static_cast<std::uint8_t>(SinkKind::Loco)&&
           c.controller_state==static_cast<std::uint8_t>(ControllerState::Walking);
  }
  // Why new motion is refused and running motion stops, or empty.
  std::string blocked(const Conditions &c,std::int64_t now) const {
    if(c.takeover)return "manual_takeover";
    if(!statusFresh(c,now))return "";
    if(c.flags&(ManualLatched|RemoteActive))return "manual_takeover";
    if(c.flags&Paused)return "paused";
    if(c.flags&Holding)return "controller_not_ready";
    return "";
  }
  double trackingError(const Feedback &feedback) const {
    double worst=0;
    for(int i=kWaist;i<kJoints;++i)worst=std::max(worst,std::abs(q_cmd_[i]-feedback.q[i]));
    return worst;
  }

  // Checks every trajectory must pass; fills the waypoints (the first is the
  // commanded pose) and their cumulative times.
  std::string admit(const Json::Value &request,std::vector<Config> &points,std::vector<double> &times,
                    Json::Value &detail) const {
    const auto &limits=model_.limits();
    const Json::Value &raw=request["points"],&dt=request["dt"],&start=request["start"];
    if(!raw.isArray()||raw.empty()||static_cast<int>(raw.size())>limits.max_points||
       !dt.isArray()||dt.size()!=raw.size()||!vector14(start))return "invalid_arm_trajectory";
    // The plan was made from the pose commanded at that moment; it must still be.
    for(int i=0;i<2*kArm;++i)if(std::abs(start[i].asDouble()-q_cmd_[kWaist+i])>limits.start_tolerance) {
      detail["joint"]=model_.jointName(kWaist+i);return "start_mismatch";
    }
    points.assign(1,q_cmd_);times.assign(1,0.0);
    for(Json::ArrayIndex index=0;index<raw.size();++index) {
      if(!vector14(raw[index])||!dt[index].isNumeric()||!std::isfinite(dt[index].asDouble()))return "invalid_arm_trajectory";
      const double seconds=dt[index].asDouble();
      if(seconds<limits.min_segment_s-1e-9)return "invalid_arm_trajectory";
      Config q=q_cmd_;
      for(int i=0;i<2*kArm;++i)q[kWaist+i]=raw[index][i].asDouble();
      detail["waypoint"]=static_cast<Json::UInt>(index);
      for(int i=kWaist;i<kJoints;++i) {
        if(q[i]<model_.lower(i)-1e-6||q[i]>model_.upper(i)+1e-6){detail["joint"]=model_.jointName(i);return "joint_limit";}
        if(std::abs(q[i]-points.back()[i])>limits.max_joint_speed*seconds+1e-6){detail["joint"]=model_.jointName(i);return "joint_speed";}
      }
      points.push_back(q);times.push_back(times.back()+seconds);
    }
    if(times.back()>limits.max_duration_s)return "arm_move_too_long";
    // Clearance from the body along the whole path, sampled joint-linear like the planner.
    PathClearance clearance(model_.clearances(points.front()));
    for(std::size_t index=1;index<points.size();++index) {
      double largest=0;
      for(int i=0;i<kJoints;++i)largest=std::max(largest,std::abs(points[index][i]-points[index-1][i]));
      const int count=std::max(1,static_cast<int>(std::ceil(largest/limits.max_check_step-1e-9)));
      for(int step=1;step<=count;++step) {
        Config q;
        for(int i=0;i<kJoints;++i)q[i]=points[index-1][i]+(points[index][i]-points[index-1][i])*(static_cast<double>(step)/count);
        const std::string blocking=clearance.step(model_.clearances(q));
        if(!blocking.empty()){detail["waypoint"]=static_cast<Json::UInt>(index-1);detail["blocking"]=blocking;return "path_through_body";}
      }
    }
    detail=Json::Value(Json::objectValue);
    return "";
  }
  static bool vector14(const Json::Value &value) {
    if(!value.isArray()||value.size()!=2*kArm)return false;
    for(const auto &item:value)if(!item.isNumeric()||!std::isfinite(item.asDouble()))return false;
    return true;
  }

  void advance(const Feedback &feedback,const Conditions &conditions,std::int64_t now,std::int64_t wall_ns,double dt) {
    const double ramp=model_.control().rate_ramp_s;
    if(!stopping_) {
      std::string reason=blocked(conditions,now);
      if(reason.empty()&&!feedbackFresh(feedback,now))reason="joint_state_stale";
      if(!reason.empty()){finishActive("interrupted",reason,wall_ns);stopping_=true;}
    }
    const double total=times_.back();
    if(stopping_) rate_=std::max(0.0,rate_-dt/ramp);
    else {
      // Speed up from rest, and slow down so that the last waypoint is met at rest.
      const double envelope=std::max(kMinRate,std::sqrt(2*std::max(0.0,total-tau_)/ramp));
      rate_=std::min(std::min(1.0,rate_+dt/ramp),envelope);
    }
    tau_=std::min(total,tau_+dt*rate_);
    std::size_t segment=1;
    while(segment+1<times_.size()&&tau_>=times_[segment])++segment;
    const double span=times_[segment]-times_[segment-1];
    const double fraction=span>0?std::min(1.0,std::max(0.0,(tau_-times_[segment-1])/span)):1.0;
    // Last line of defence: no joint steps faster than the speed limit, whatever the clock did.
    const double step=model_.limits().max_joint_speed*std::max(dt,1e-4)*1.01+1e-9;
    bool arrived=tau_>=total;
    for(int i=0;i<kJoints;++i) {
      const double wanted=points_[segment-1][i]+(points_[segment][i]-points_[segment-1][i])*fraction;
      q_cmd_[i]=std::min(std::max(wanted,q_cmd_[i]-step),q_cmd_[i]+step);
      if(std::abs(q_cmd_[i]-points_.back()[i])>1e-9)arrived=false;
    }
    if(stopping_&&rate_<=0.0){state_=State::Holding;clearTrajectory();}
    else if(!stopping_&&arrived) {
      // The command is at the last waypoint. The move is finished when the arm is.
      if(settle_since_<0)settle_since_=now;
      if(feedbackFresh(feedback,now)&&trackingError(feedback)<=model_.control().arrival_error_rad) {
        finishActive("finished","arrived",wall_ns);state_=State::Holding;clearTrajectory();
        if(fault_=="tracking_error")fault_.clear();
      } else if(now-settle_since_>ns(model_.control().arrival_wait_s)) {
        // It never got there: stop commanding the target and hold where the arm is.
        finishActive("interrupted","tracking_error",wall_ns);
        for(int i=kWaist;i<kJoints;++i)q_cmd_[i]=feedback.q[i];
        state_=State::Holding;clearTrajectory();over_since_=-1;fault_="tracking_error";
        if(++resets_>=kTrackingResetLimit)beginRelease(model_.control().release_s,"arm_not_following");
      }
    }
  }

  void watchTracking(const Feedback &feedback,std::int64_t now,std::int64_t wall_ns) {
    if(weight_<1.0||!feedbackFresh(feedback,now))return;
    const double error=trackingError(feedback);
    if(!active_.empty()) {
      auto &result=records_.at(active_).result;
      if(error>result["max_tracking_error_rad"].asDouble())result["max_tracking_error_rad"]=round6(error);
    }
    if(error<=model_.control().tracking_error_rad) {
      over_since_=-1;
      if(clean_since_<0)clean_since_=now;
      else if(now-clean_since_>ns(2.0))resets_=0;
      return;
    }
    clean_since_=-1;
    if(over_since_<0){over_since_=now;return;}
    if(now-over_since_<=ns(model_.control().tracking_error_s))return;
    // Something keeps the arm from its command: stop pushing and hold where it is.
    finishActive("interrupted","tracking_error",wall_ns);
    for(int i=kWaist;i<kJoints;++i)q_cmd_[i]=feedback.q[i];
    state_=State::Holding;clearTrajectory();over_since_=-1;
    fault_="tracking_error";
    if(++resets_>=kTrackingResetLimit)beginRelease(model_.control().release_s,"arm_not_following");
  }

  void beginRelease(double duration,const std::string &fault) {
    state_=State::Releasing;release_duration_=duration;tail_ticks_=kReleaseTailTicks;
    clearTrajectory();
    if(!fault.empty())fault_=fault;
  }
  void clearTrajectory(){points_.clear();times_.clear();tau_=0;rate_=0;stopping_=false;settle_since_=-1;active_.clear();}
  // Close the running move's receipt; the motion itself is handled by the caller.
  void finishActive(const std::string &status,const std::string &reason,std::int64_t wall_ns) {
    if(active_.empty()||records_.at(active_).result["status"]!="executing")return;
    auto &result=records_.at(active_).result;
    result["status"]=status;result["reason"]=reason;result["ended_wall_ns"]=Json::Int64(wall_ns);
    result["ok"]=status=="finished";
    last_=active_;
  }
  static Json::Value base(const std::string &id,const std::string &owner) {
    Json::Value result(Json::objectValue);result["ok"]=true;result["kind"]="arm_move";
    result["id"]=id;result["owner"]=owner;return result;
  }
  static Json::Value rejection(const std::string &id,const std::string &owner,const std::string &error) {
    Json::Value result=base(id,owner);result["ok"]=false;result["accepted"]=false;result["status"]="rejected";
    result["error"]=error;return result;
  }
  void store(const std::string &id,Record record) {
    order_.push_back(id);records_[id]=std::move(record);
    // Bounded memory: forget the oldest receipts, never the running or the latest one.
    std::size_t scanned=0;
    while(records_.size()>kMaxRecords&&scanned++<order_.size()) {
      const std::string oldest=order_.front();order_.pop_front();
      if(oldest!=active_&&oldest!=last_&&oldest!=id)records_.erase(oldest);
      else order_.push_back(oldest);
    }
  }

  const Model &model_;
  State state_{State::Released};
  double weight_{0},release_duration_{1},tau_{0},rate_{0};
  int tail_ticks_{0},resets_{0};
  bool stopping_{false};
  Config q_cmd_{};
  std::int64_t last_tick_{0},over_since_{-1},clean_since_{-1},settle_since_{-1};
  std::vector<Config> points_;std::vector<double> times_;
  std::map<std::string,Record> records_;std::deque<std::string> order_;
  std::string active_,last_,fault_;
};

// Arms that an earlier instance of the outlet may still be holding. That instance
// leaves a marker file when it dies with the arms taken; its last command can
// stay in effect on the robot. The successor takes the arms where they are and
// hands them back as soon as it can see the joints.
class Recovery {
public:
  // leftover: the marker of a dead predecessor exists.
  // once: this process exists only to hand the arms back (operator request) and
  //       gives up after `patience_ns` without joint state; a serving process waits.
  Recovery(bool leftover,bool once,std::int64_t started_ns,std::int64_t patience_ns=2000000000LL)
  : pending_(leftover||once),leftover_(leftover),once_(once),started_ns_(started_ns),patience_ns_(patience_ns) {}

  // Before every control tick. `stopping`: the process was asked to exit.
  void step(ArmOutletCore &core,const Feedback &feedback,std::int64_t now,bool stopping) {
    if(!pending_)return;
    if(core.holdsArms())pending_=false;  // a fresh take replaces whatever was left in effect
    else if(core.recover(feedback,now))pending_=false;
    else if(stopping||(once_&&now-started_ns_>patience_ns_)){pending_=false;failed_=true;}
    else if(now-started_ns_>patience_ns_)waiting_=true;
  }
  bool pending() const {return pending_;}
  // The hand-back was needed and could not be done.
  bool failed() const {return failed_;}
  // No joint state yet; still trying.
  bool waiting() const {return pending_&&waiting_;}
  // The predecessor's marker must survive this process: its arms were never taken back.
  bool keepMarker() const {return failed_&&leftover_;}
private:
  bool pending_,leftover_,once_,failed_{false},waiting_{false};
  std::int64_t started_ns_,patience_ns_;
};

// One request of the wire protocol (JSON datagrams) against the core. Shared by
// the SDK process and the simulator used in tests.
inline Json::Value handle(ArmOutletCore &core,const Json::Value &request,const Feedback &feedback,
                          const Conditions &conditions,std::int64_t now,std::int64_t wall_ns) {
  Json::Value reply(Json::objectValue);
  const std::string op=request["op"].asString();
  if(!request.isObject()||request["v"].asInt()!=1){reply["ok"]=false;reply["error"]="unsupported_arm_protocol";}
  else if(op=="status")reply["ok"]=true;
  else if(op=="engage")reply=core.engage(feedback,conditions,now);
  else if(op=="release")reply=core.release(request["owner"].asString(),request["reason"].asString(),
                                           request["force"].asBool(),wall_ns);
  else if(op=="move")reply=core.move(request,feedback,conditions,now,wall_ns);
  else if(op=="cancel")reply=core.cancel(request["owner"].asString(),request["id"].asString(),
                                         request["reason"].asString(),wall_ns);
  else if(op=="query")reply=core.query(request["id"].asString());
  else {reply["ok"]=false;reply["error"]="unknown_arm_operation";}
  reply["v"]=1;reply["seq"]=request["seq"];reply["op"]=op;
  reply["arm"]=core.status(feedback,conditions,now);
  return reply;
}

}  // namespace navigation_bridge::arm
