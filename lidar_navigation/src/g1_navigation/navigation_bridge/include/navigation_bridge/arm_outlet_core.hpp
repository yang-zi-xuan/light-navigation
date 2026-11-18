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
//   handheld input, pause              -> hand back in the regular mode
//   cancel                            -> slow to a stop and keep holding
//   official controller loses arm capability -> hand the arms back at once
//   joint feedback or outlet status lost -> hand the arms back
//   arm not following its command      -> hold where the arm actually is
// A move is "finished" only when the measured joints have reached the last
// waypoint, not when the command has.
#include "navigation_bridge/arm_kinematics.hpp"
#include "navigation_bridge/ipc_protocol.hpp"
#include "navigation_bridge/arm_sdk_startup.hpp"

#include <array>
#include <cstdint>
#include <deque>
#include <optional>

namespace navigation_bridge::arm {

constexpr std::size_t kMaxRecords=256;
constexpr int kReleaseTailTicks=10;      // weight 0 is repeated this often before going silent
constexpr int kTrackingResetLimit=5;     // consecutive holds at the measured pose before giving the arms back
constexpr double kMinRate=0.1;           // slowest approach to the last waypoint, as a share of planned speed
constexpr double kNativeFreshS=0.1;
constexpr double kNativeAnchorLimit=0.05;
constexpr double kNativeTrackingLimit=0.05;
constexpr double kRegularStatusFreshS=0.25;
constexpr double kHandbackTimeoutS=2.0;
constexpr double kCorrectionDeadlineS=2.0;
constexpr double kWaistPositionToleranceM=0.010;
constexpr double kWaistOrientationToleranceRad=0.0523598776;
constexpr double kFinalPositionToleranceM=0.020;
constexpr double kFinalOrientationToleranceRad=0.104719755;
enum class ArmAdmissionMode {Qualified,Integration};
enum class ArmControllerPolicy {Legacy,RegularReserved};

struct NativeArmReference {
  bool seen{false},valid{false};
  std::int64_t stamp_ns{0};
  std::int64_t stable_for_ns{0};  // consecutive qualified native/body observations, from the SDK tracker
  Config q{},dq{},kp{},kd{},tau{};
};
struct Feedback {
  bool seen{false};
  std::int64_t stamp_ns{0};  // monotonic time the last joint state arrived
  Config q{},dq{};
  NativeArmReference native;
  Config tau_est{};
  bool gravity_required{false},gravity_valid{false};
  Config gravity_tau{};
  bool body_seen{false};
  std::array<double,12> leg_q{},leg_dq{};
  std::array<double,3> imu_rpy{},imu_gyro{};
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
struct Output {
  bool publish{false};double weight{0};Config q{};
  bool native_pd{false};Config kp{},kd{},tau{};
};

struct CorrectionJob {
  std::string id,owner,side;
  std::uint64_t revision;
  Config q;
  std::array<double,3> target;
  std::optional<std::array<double,3>> orientation;
  double speed;
};

inline std::string compactJson(const Json::Value &value) {
  Json::StreamWriterBuilder builder;builder["indentation"]="";
  return Json::writeString(builder,value);
}

class ArmOutletCore {
public:
  enum class State {Released,Engaging,Holding,Moving,Releasing};

  explicit ArmOutletCore(const Model &model,ArmAdmissionMode admission_mode=ArmAdmissionMode::Qualified,
                         ArmControllerPolicy controller_policy=ArmControllerPolicy::Legacy)
  : model_(model),admission_mode_(admission_mode),controller_policy_(controller_policy) {
    if(admission_mode!=ArmAdmissionMode::Qualified&&admission_mode!=ArmAdmissionMode::Integration)
      throw std::invalid_argument("invalid arm admission mode");
  }

  // ---- commands -------------------------------------------------------------
  // Take the arms: hold the measured pose and blend the weight in.
  Json::Value engage(const Feedback &feedback,const Conditions &conditions,std::int64_t now) {
    Json::Value result(Json::objectValue);
    std::string error;
    if(state_==State::Releasing)error="arm_releasing";
    else if(handbackUnconfirmed())error="arm_handback_unconfirmed";
    else if(regularOnly()&&!(error=blocked(conditions,now)).empty()) {}
    else if(regularOnly()&&!controllerArmReady(conditions,now))error="regular_mode_not_reserved";
    else if(state_!=State::Released){result["ok"]=true;result["accepted"]=true;result["already_engaged"]=true;return result;}
    else if(!feedbackFresh(feedback,now))error="joint_state_unavailable";
    else if(!controllerArmReady(conditions,now))error="controller_not_ready";
    else if(!regularOnly()&&!(error=blocked(conditions,now)).empty()) {}
    else if(!sane(feedback.q))error="joint_state_invalid";
    Config candidate_kp{},candidate_kd{},candidate_tau{};
    const bool stationary=conditions.controller_state==static_cast<std::uint8_t>(ControllerState::ArmsOnly);
    if(error.empty()&&!stationary&&feedback.gravity_required&&!gravityFresh(feedback,now))
      error="gravity_feedback_invalid";
    if(error.empty()&&state_==State::Released&&stationary)
      error=nativeReferenceProblem(feedback,now,feedback.q,candidate_kp,candidate_kd,candidate_tau);
    if(!error.empty()){result["ok"]=false;result["accepted"]=false;result["error"]=error;return result;}
    native_pd_=stationary;
    for(auto &history:measured_clearance_)history.reset();
    if(native_pd_) {
      native_anchor_=feedback.q;native_kp_=candidate_kp;native_kd_=candidate_kd;native_tau_=candidate_tau;
      native_reference_=feedback.native;
      native_conditions_=conditions;native_leg_anchor_=feedback.leg_q;native_rpy_anchor_=feedback.imu_rpy;
      if(integrationMeasuredCollisionCheck())for(int side=0;side<2;++side)
        measured_clearance_[side].emplace(model_.clearances(feedback.q,side));
    }
    q_cmd_=feedback.q;weight_=0;state_=State::Engaging;fault_.clear();
    if(regularOnly()) {
      handback_pending_=true;
      handback_confirmed_=false;
      handback_evidence_=NativeHandbackEvidence{};
    }
    source_reference_change_detail_=Json::Value();
    fault_snapshot_=Json::Value();
    resetJointVelocityEvidence();
    resetThresholdStopEvidence(0);
    resetThresholdStopEvidence(1);
    over_since_=clean_since_=-1;resets_=0;last_tick_=now;
    result["ok"]=true;result["accepted"]=true;
    return result;
  }

  // Hand the arms back. A move of another owner is not interrupted unless forced.
  Json::Value release(const std::string &owner,const std::string &reason,bool force,std::int64_t wall_ns) {
    Json::Value result(Json::objectValue);
    if(state_==State::Released||state_==State::Releasing){result["ok"]=true;result["accepted"]=true;return result;}
    const std::string active_owner=!active_.empty()?records_.at(active_).owner:
      pose_?pose_->owner:"";
    if(state_==State::Moving&&!active_owner.empty()&&active_owner!=owner&&!force) {
      result["ok"]=false;result["accepted"]=false;result["error"]="arm_move_active";
      result["active_owner"]=active_owner;return result;
    }
    finishActive("cancelled",reason.empty()?"released":reason,wall_ns);
    beginRelease(model_.control().release_s,"");
    result["ok"]=true;result["accepted"]=true;
    return result;
  }

  // request: owner, id, start[14], points[n][14], dt[n], and optional pelvis target.
  Json::Value move(const Json::Value &request,const Feedback &feedback,const Conditions &conditions,
                   std::int64_t now,std::int64_t wall_ns) {
    const std::string id=request["id"].asString(),owner=request["owner"].asString();
    if(id.empty()||owner.empty())return rejection(id,owner,"invalid_request_identity");
    const std::string signature=compactJson(request["points"])+compactJson(request["dt"])+
      compactJson(request["pelvis_target"]);
    auto found=records_.find(id);
    if(found!=records_.end()) {
      if(found->second.tombstone)return found->second.result;
      if(found->second.owner!=owner||found->second.signature!=signature)return rejection(id,owner,"request_id_conflict");
      Json::Value replay=found->second.result;replay["replayed"]=true;return replay;
    }
    Record record;record.owner=owner;record.signature=signature;record.result=base(id,owner);
    record.result["reason"]=request["reason"].asString();
    std::vector<Config> points;std::vector<double> times;
    std::optional<PelvisTarget> pose;
    Json::Value detail(Json::objectValue);
    std::string error;
    if(state_==State::Released||state_==State::Releasing)error="arm_not_engaged";
    else if(state_==State::Engaging)error="arm_engaging";
    else if(state_==State::Moving)error="arm_move_active";
    else if(!controllerArmReady(conditions,now))error="controller_not_ready";
    else if(!(error=blocked(conditions,now)).empty()) {}
    else if(!feedbackFresh(feedback,now))error="joint_state_unavailable";
    else if(native_pd_&&!(error=stationaryProblem(feedback,conditions,now)).empty()) {}
    else if(!native_pd_&&conditions.controller_state==static_cast<std::uint8_t>(ControllerState::ArmsOnly))error="controller_scope_changed";
    else if(!(error=parsePelvisTarget(request["pelvis_target"],id,owner,pose)).empty()) {}
    else error=admit(request,points,times,detail,pose?&*pose:nullptr);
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
    clearPose();
    pose_=std::move(pose);
    if(pose_) {
      pose_move_deadline_=now+ns(model_.limits().max_duration_s+model_.control().arrival_wait_s);
      auto observed=*pose_;
      std::copy_n(feedback.q.begin(),kWaist,observed.waist.begin());
      std::vector<Config> observed_points;
      std::vector<double> observed_times;
      if(waistDrift(*pose_,feedback,q_cmd_)||waistDrift(*pose_,feedback,points_.back())||
         (observed.waist!=pose_->waist&&!admit(request,observed_points,observed_times,detail,&observed).empty()))
        requestCorrection(feedback,now);
    }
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
    if(pose_&&pose_->owner==owner&&(id.empty()||id==pose_->id)) {
      if(state_==State::Moving)stopping_=true;
      clearPose();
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

  std::optional<CorrectionJob> takeCorrectionJob() {
    auto job=std::move(correction_job_);
    correction_job_.reset();
    return job;
  }

  bool submitCorrection(const CorrectionJob &job,const Json::Value &plan,const Feedback &feedback,
                        const Conditions &conditions,std::int64_t now,std::int64_t wall_ns) {
    if(!pose_||!correction_deadline_||job.revision!=correction_revision_||
       job.id!=pose_->id||job.owner!=pose_->owner||stopping_||
       (state_!=State::Moving&&state_!=State::Holding))return false;
    if(now>=correction_deadline_)return false;
    if(!feedbackFresh(feedback,now)||!sane(feedback.q)||
       !controllerArmReady(conditions,now)||!blocked(conditions,now).empty()) {
      correction_result_=std::make_pair(job,plan);
      correction_status_="waiting_for_fresh_feedback";
      return false;
    }
    PelvisTarget replacement=*pose_;
    if(!plan.isObject()||!readTriple(plan["waist_reference"],replacement.waist)) {
      correction_status_=plan.isObject()&&plan["error"].isString()?
        plan["error"].asString():"invalid_ik_result";
      correctionFailed("waist_correction_no_path",wall_ns);
      return false;
    }
    for(int i=0;i<kWaist;++i) {
      if(std::abs(replacement.waist[i]-job.q[i])>1e-6) {
        correctionFailed("waist_correction_invalid",wall_ns);
        return false;
      }
    }
    std::vector<Config> points;
    std::vector<double> times;
    Json::Value detail(Json::objectValue);
    const auto error=admit(plan,points,times,detail,&replacement);
    if(!error.empty()) {
      correctionFailed("waist_correction_"+error,wall_ns);
      return false;
    }
    auto observed=replacement;
    std::copy_n(feedback.q.begin(),kWaist,observed.waist.begin());
    const auto recheck=observed.waist==replacement.waist?std::string{}:
      admit(plan,points,times,detail,&observed);
    if(!recheck.empty()) {
      requestCorrection(feedback,now);
      correction_status_=recheck=="pose_target_mismatch"?"waist_changed_during_solve":recheck;
      return false;
    }
    pose_=std::move(observed);
    correction_deadline_=0;
    correction_job_.reset();
    correction_result_.reset();
    correction_status_="accepted";
    points_=std::move(points);
    times_=std::move(times);
    tau_=0;
    rate_=0;
    settle_since_=-1;
    state_=State::Moving;
    ++correction_count_;
    if(!active_.empty())records_.at(active_).result["waist_corrections"]=correction_count_;
    return true;
  }

  // Process exit: hand the arms back within the configured ramp.
  void shutdown(std::int64_t wall_ns) {
    if(state_==State::Released)return;
    if(state_==State::Releasing) {
      if(regularOnly()&&fault_.empty())fault_="arm_outlet_stopping";
      return;
    }
    finishActive("interrupted","arm_outlet_stopping",wall_ns);
    beginRelease(model_.control().release_s,regularOnly()?"arm_outlet_stopping":"");
  }
  // Adapter-side publication failure: never restart or lengthen a hand-back.
  void faultRelease(const std::string &reason,std::int64_t wall_ns) {
    if(state_==State::Released)return;
    finishActive("interrupted",reason,wall_ns);
    if(state_==State::Releasing) {
      release_duration_=std::min(release_duration_,model_.control().fast_release_s);
      if(!reason.empty())fault_=reason;
    } else beginRelease(model_.control().fast_release_s,reason);
  }
  // A previous instance died while holding the arms: take them where they are
  // and blend out, instead of leaving the last command in effect.
  bool recover(const Feedback &feedback,std::int64_t now) {
    if(regularOnly()||state_!=State::Released||!feedbackFresh(feedback,now)||!sane(feedback.q))return false;
    q_cmd_=feedback.q;weight_=1;last_tick_=now;
    beginRelease(model_.control().release_s,"recovered_after_restart");
    return true;
  }

  void publicationResult(const Output &output,bool success,std::int64_t now,std::int64_t wall_ns) {
    if(!regularOnly()||!output.publish||state_==State::Released)return;
    if(state_==State::Releasing)handback_evidence_.wrote(now,output.weight,success);
    if(!success)faultRelease("arm_publication_failed",wall_ns);
  }

  // ---- control tick -----------------------------------------------------------
  Output tick(const Feedback &feedback,const Conditions &conditions,std::int64_t now,std::int64_t wall_ns) {
    const double period=1.0/model_.control().rate_hz;
    const double dt=std::min(std::max((now-last_tick_)*1e-9,0.0),2*period);
    last_tick_=now;
    Output out;
    if(state_==State::Released)return out;
    updateJointVelocityEvidence(feedback,now);
    const bool releasing_at_start=state_==State::Releasing;
    // Preserve the measured path's escape history across the whole Integration
    // session, independently of planned command clearances and tracking error.
    // Each arm has its own history so the other arm's pre-existing overlap
    // cannot conceal a newly entered or deepened overlap on this arm.
    std::string measured_collision;
    if(native_pd_&&integrationMeasuredCollisionCheck()&&feedbackFresh(feedback,now)&&sane(feedback.q)) {
      for(int side=0;side<2;++side) {
        const std::string volume=measured_clearance_[side]?
          measured_clearance_[side]->step(model_.clearances(feedback.q,side)):"history_unavailable";
        if(measured_collision.empty()&&!volume.empty())
          measured_collision="measured_path_through_body:"+std::string(side==0?"left:":"right:")+volume;
      }
    }
    if(state_!=State::Releasing) {
      // Conditions under which the arms must go back to the official controller.
      const auto regular_block=regularOnly()?blocked(conditions,now):std::string{};
      if(!statusFresh(conditions,now)){finishActive("interrupted","controller_status_lost",wall_ns);
        captureNativeFault("controller_status_lost",feedback,conditions,now);
        beginRelease(native_pd_||regularOnly()?model_.control().fast_release_s:model_.control().release_s,"controller_status_lost");}
      else if(!regular_block.empty()) {
        finishActive("interrupted",regular_block,wall_ns);
        beginRelease(model_.control().fast_release_s,regular_block);
      }
      else if(!controllerArmReady(conditions,now)){finishActive("interrupted","controller_not_ready",wall_ns);
        captureNativeFault("controller_not_ready",feedback,conditions,now);
        beginRelease(model_.control().fast_release_s,"controller_not_ready");}
      else if(native_pd_) {
        std::string problem=stationaryProblem(feedback,conditions,now);
        if(problem.empty())problem=measured_collision;
        if(!model_.control().runtime_threshold_protection_enabled) {
          resetThresholdStopEvidence(0);problem.clear();
        } else if(isThresholdStop(problem)) {
          if(!thresholdStopConfirmed(problem,feedback,now,0))problem.clear();
        } else resetThresholdStopEvidence(0);
        if(!problem.empty()) {
          captureNativeFault(problem,feedback,conditions,now);
          if(problem=="native_reference_changed"&&source_reference_change_detail_.isNull())
            source_reference_change_detail_=sourceReferenceChange(feedback);
          finishActive("interrupted",problem,wall_ns);beginRelease(model_.control().fast_release_s,problem);
        }
      } else if(conditions.controller_state==static_cast<std::uint8_t>(ControllerState::ArmsOnly)) {
        finishActive("interrupted","controller_scope_changed",wall_ns);beginRelease(model_.control().fast_release_s,"controller_scope_changed");
      }
      else if(!feedback.seen||now-feedback.stamp_ns>ns(model_.control().lowstate_release_s)) {
        finishActive("interrupted","joint_state_lost",wall_ns);beginRelease(model_.control().release_s,"joint_state_lost");
      }
      else if(feedback.gravity_required&&!gravityFresh(feedback,now)) {
        finishActive("interrupted","gravity_feedback_invalid",wall_ns);
        beginRelease(model_.control().fast_release_s,"gravity_feedback_invalid");
      }
      else if(feedback.gravity_required&&model_.control().runtime_threshold_protection_enabled) {
        const auto limit=model_.control().torque_limit;
        int axis=kWaist;
        for(;axis<kJoints;++axis)if(std::abs(feedback.tau_est[axis])>limit[axis])break;
        if(axis==kJoints)resetThresholdStopEvidence(0);
        else if(thresholdStopConfirmed("measured_torque_limit",feedback,now,0)) {
          finishActive("interrupted","measured_torque_limit",wall_ns);
          beginRelease(model_.control().fast_release_s,"measured_torque_limit");
        }
      }
    }
    if(releasing_at_start&&model_.control().runtime_threshold_protection_enabled&&!measured_collision.empty()) {
      captureNativeFault(measured_collision,feedback,conditions,now);
      faultRelease(measured_collision,wall_ns);
    }
    if(releasing_at_start&&regularOnly()&&fault_.empty()) {
      const auto reason=statusFresh(conditions,now)?blocked(conditions,now):"controller_status_lost";
      if(!reason.empty())faultRelease(reason,wall_ns);
    }
    if(pose_&&!stopping_&&(state_==State::Moving||state_==State::Holding)) {
      const bool fresh=feedbackFresh(feedback,now);
      const bool valid=sane(feedback.q);
      if(correction_deadline_&&state_==State::Holding&&fresh&&valid) {
        Config commanded=q_cmd_;
        std::copy_n(feedback.q.begin(),kWaist,commanded.begin());
        if(!waistDrift(*pose_,feedback,q_cmd_)&&
           poseWithin(*pose_,commanded,kWaistPositionToleranceM,kWaistOrientationToleranceRad)) {
          invalidateCorrection();
          correction_status_="waist_returned_within_tolerance";
        }
      }
      if(fresh&&!valid)
        correctionFailed("joint_state_invalid",wall_ns);
      else if((correction_deadline_&&now>=correction_deadline_)||
         (!active_.empty()&&now>=pose_move_deadline_))
        correctionFailed("waist_correction_timeout",wall_ns);
      else if(correction_result_&&fresh) {
        auto result=std::move(*correction_result_);
        correction_result_.reset();
        submitCorrection(result.first,result.second,feedback,conditions,now,wall_ns);
      } else if(!correction_deadline_&&fresh&&valid&&
              (waistDrift(*pose_,feedback,q_cmd_)||
               (state_==State::Moving&&waistDrift(*pose_,feedback,points_.back()))))
        requestCorrection(feedback,now);
    }
    if(state_==State::Engaging) {
      weight_=std::min(1.0,weight_+dt/model_.control().engage_s);
      if(weight_>=1.0)state_=State::Holding;
    } else if(state_==State::Moving&&!correction_deadline_) {
      const Config before=q_cmd_;
      advance(feedback,conditions,now,wall_ns,dt);
      if(native_pd_) {
        std::string problem=stationaryOutputProblem(feedback,q_cmd_);
        const bool threshold=isThresholdStop(problem);
        if(!model_.control().runtime_threshold_protection_enabled) {
          resetThresholdStopEvidence(1);
          // Thresholds may no longer interrupt a trajectory during this run.
          problem.clear();
        } else if(threshold&&!thresholdStopConfirmed(problem,feedback,now,1))problem.clear();
        else if(!threshold)resetThresholdStopEvidence(1);
        if(!problem.empty()) {
          captureNativeFault(problem,feedback,conditions,now);
          q_cmd_=before;finishActive("interrupted",problem,wall_ns);
          beginRelease(model_.control().fast_release_s,problem);
        }
      }
    } else if(state_==State::Releasing) {
      weight_=std::max(0.0,weight_-dt/release_duration_);
      if(weight_<=0.0) {
        if(handback_zero_ns_==0)handback_zero_ns_=now;
        const bool tail_done=--tail_ticks_<0;
        if(regularOnly())handback_confirmed_=handback_evidence_.confirmed();
        if(tail_done&&(!regularOnly()||handback_confirmed_||handback_evidence_.failed()||
           now-handback_zero_ns_>=ns(kHandbackTimeoutS))) {
          if(handback_confirmed_)handback_pending_=false;
          state_=State::Released;native_pd_=false;return out;
        }
      }
    }
    if(!native_pd_&&(state_==State::Holding||state_==State::Moving))watchTracking(feedback,now,wall_ns);
    out.publish=true;out.weight=weight_;out.q=q_cmd_;
    out.native_pd=native_pd_;
    for(int i=0;i<kJoints;++i) {
      out.kp[i]=native_pd_?native_kp_[i]:model_.control().kp[i];
      out.kd[i]=native_pd_?native_kd_[i]:model_.control().kd[i];
    }
    if(native_pd_)out.tau=native_tau_;
    else if(feedback.gravity_required&&weight_>0)applyGravityCommand(feedback,now,out);
    last_feedforward_=out.tau;
    return out;
  }

  // ---- reporting --------------------------------------------------------------
  Json::Value status(const Feedback &feedback,const Conditions &conditions,std::int64_t now) const {
    Json::Value out(Json::objectValue);
    out["state"]=stateName();out["engaged"]=engaged();out["weight"]=round6(weight_);
    out["handback_confirmed"]=handbackConfirmed();
    out["end_effector"]=model_.endEffector();
    std::string hold=blocked(conditions,now);
    if(regularOnly()&&hold.empty()&&!controllerArmReady(conditions,now))hold="regular_mode_not_reserved";
    if(!regularOnly()&&hold.empty()&&conditions.controller_state==static_cast<std::uint8_t>(ControllerState::ArmsOnly)&&
       conditions.sink==static_cast<std::uint8_t>(SinkKind::Loco)) {
      if(native_pd_)hold=stationaryProblem(feedback,conditions,now);
      else {Config kp{},kd{},tau{};hold=nativeReferenceProblem(feedback,now,feedback.q,kp,kd,tau);}
    }
    out["hold"]=hold.empty()?"none":hold;
    if(!fault_.empty())out["fault"]=fault_;
    out["protection_limits"]=protectionLimits();
    if(!fault_snapshot_.isNull())out["fault_snapshot"]=fault_snapshot_;
    const auto reference_limits=sourceReferenceChangeLimits();
    Json::Value source_limits(Json::objectValue);
    source_limits["q_rad"]=reference_limits.q_rad;source_limits["dq_rad_s"]=reference_limits.dq_rad_s;
    source_limits["tau_nm"]=reference_limits.tau_nm;source_limits["kp"]=reference_limits.kp;
    source_limits["kd"]=reference_limits.kd;
    out["source_reference_change_limits"]=source_limits;
    if(!source_reference_change_detail_.isNull()) {
      out["source_reference_change_detail"]=source_reference_change_detail_;
      if(fault_=="native_reference_changed")out["fault_detail"]=source_reference_change_detail_;
    }
    Json::Value controller(Json::objectValue);
    controller["admission_mode"]=admission_mode_==ArmAdmissionMode::Integration?"integration":"qualified";
    controller["motion_range"]=qualifiedAdmission()&&
      conditions.controller_state==static_cast<std::uint8_t>(ControllerState::ArmsOnly)?"engage_anchor":"model_joint_limits";
    controller["motion_validated"]=false;  // configuration/reference checks never establish real motion acceptance
    controller["walking"]=controllerWalking(conditions,now);
    controller["arm_regular_reserved"]=regularOnly()&&regularModeReserved(conditions,now)&&hold.empty();
    controller["arm_sdk_available"]=controllerArmReady(conditions,now)&&hold.empty()&&feedbackFresh(feedback,now);
    controller["scope"]=conditions.sink==static_cast<std::uint8_t>(SinkKind::Loco)&&
      conditions.controller_state==static_cast<std::uint8_t>(ControllerState::ArmsOnly)?"stationary":
      (controllerWalking(conditions,now)?"walking":"unavailable");
    const bool measured_collision_check=integrationMeasuredCollisionCheck()&&
      conditions.sink==static_cast<std::uint8_t>(SinkKind::Loco)&&
      conditions.controller_state==static_cast<std::uint8_t>(ControllerState::ArmsOnly);
    out["measured_collision_check_enabled"]=controller["measured_collision_check_enabled"]=measured_collision_check;
    out["collision_policy"]=controller["collision_policy"]=measured_collision_check?"runtime_checked":"planned_only";
    controller["sink"]=sinkName(conditions.status_seen?conditions.sink:0);
    controller["state"]=controllerStateName(conditions.status_seen?conditions.controller_state:0);
    controller["fsm_id"]=conditions.fsm_id;controller["fsm_mode"]=conditions.fsm_mode;
    controller["status_age_s"]=conditions.status_seen?round6((now-conditions.status_ns)*1e-9):-1.0;
    out["controller"]=controller;
    out["native_pd"]=nativePdActive();
    if(nativePdActive()) {
      out["engage_anchor"]=array(native_anchor_);
      out["native_kp"]=array(native_kp_);out["native_kd"]=array(native_kd_);out["native_ff"]=array(native_tau_);
      out["anchor_limit_rad"]=qualifiedAdmission()?Json::Value(kNativeAnchorLimit):Json::Value(Json::nullValue);
      out["motion_range"]=qualifiedAdmission()?"engage_anchor":"model_joint_limits";
      out["tracking_limit_rad"]=nativeTrackingLimit();
      out["active_joint_speed_limit_rad_s"]=qualifiedAdmission()?0.15:model_.limits().max_joint_speed;
      out["native_source_guard"]=qualifiedAdmission()?"full_reference":"waist_reference";
      out["torque_guard"]=qualifiedAdmission()?"native_reference_and_output":"sdk_output_and_measured";
      Config torque_limits{};for(int i=0;i<kJoints;++i)torque_limits[i]=nativeTorqueLimit(i);
      out["torque_limits_nm"]=array(torque_limits);
    }
    out["joint_state_age_s"]=feedback.seen?round6((now-feedback.stamp_ns)*1e-9):-1.0;
    out["pelvis_target_supported"]=true;
    if(feedback.seen)out["q"]=array(feedback.q);
    out["gravity_required"]=feedback.gravity_required;
    out["gravity_valid"]=gravityFresh(feedback,now);
    out["tau_ff"]=array(state_==State::Released?Config{}:last_feedforward_);
    if(!correction_status_.empty())out["waist_correction_status"]=correction_status_;
    if(feedbackFresh(feedback,now)&&finite(feedback.tau_est))out["tau_est"]=array(feedback.tau_est);
    if(pose_) {
      auto &target=out["pelvis_target"];
      target["side"]=pose_->side==0?"left":"right";
      target["xyz"]=triple(pose_->xyz);
      if(pose_->rpy)target["rpy"]=triple(*pose_->rpy);
      target["speed_m_s"]=pose_->speed;
      out["waist_reference_rad"]=triple(pose_->waist);
      out["waist_correction_pending"]=correction_deadline_!=0;
      out["waist_corrections"]=correction_count_;
    }
    if(state_!=State::Released) {
      out["q_cmd"]=array(q_cmd_);
      if(feedback.seen)out["tracking_error_rad"]=round6(trackingError(feedback));
    }
    out["tracking_resets"]=resets_;
    const std::string id=!active_.empty()?active_:last_;
    if(!id.empty()) {
      Json::Value report(Json::objectValue);const auto &result=records_.at(id).result;
      for(const char *key:{"id","owner","status","reason","duration_s","points","max_tracking_error_rad","waist_corrections",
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
  bool handbackConfirmed() const {return regularOnly()&&state_==State::Released&&handback_confirmed_;}
  bool handbackUnconfirmed() const {return state_==State::Released&&handback_pending_;}
  bool nativePdActive() const {return native_pd_&&state_!=State::Released;}
  const Json::Value &faultSnapshot() const {return fault_snapshot_;}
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
  struct PelvisTarget {
    std::string id,owner;
    int side{0};
    std::array<double,3> xyz{},waist{};
    std::optional<std::array<double,3>> rpy;
    double speed{0.15};
  };
  static std::int64_t ns(double seconds){return static_cast<std::int64_t>(seconds*1e9);}
  static constexpr double kThresholdStopDurationS=0.5;
  static bool isThresholdStop(const std::string &reason) {
    static const std::array<const char *,18> reasons{{
      "body_leg_velocity","body_leg_displacement","body_attitude_invalid","body_attitude_changed",
      "body_angular_velocity","joint_limit","joint_velocity_limit","joint_velocity_not_stationary",
      "measured_torque_limit","native_feedforward_limit","native_total_torque_limit",
      "native_torque_mismatch","native_reference_changed","stationary_tracking_error",
      "stationary_anchor_limit","tracking_error","path_through_body","measured_path_through_body"
    }};
    for(const auto *candidate:reasons)if(reason==candidate)return true;
    if(reason.rfind("measured_path_through_body",0)==0)return true;
    return false;
  }
  bool thresholdStopConfirmed(const std::string &reason,const Feedback &feedback,std::int64_t now,int scope) {
    if(!feedback.seen||feedback.stamp_ns<=0||feedback.stamp_ns>now||
       now-feedback.stamp_ns>ns(kNativeFreshS)) {
      resetThresholdStopEvidence(scope);return false;
    }
    if(reason!=threshold_stop_reason_[scope]) {
      threshold_stop_reason_[scope]=reason;
      threshold_stop_first_ns_[scope]=threshold_stop_last_ns_[scope]=feedback.stamp_ns;
      return false;
    }
    if(feedback.stamp_ns<=threshold_stop_last_ns_[scope])return false;
    if(feedback.stamp_ns-threshold_stop_last_ns_[scope]>ns(kNativeFreshS)) {
      threshold_stop_first_ns_[scope]=feedback.stamp_ns;
      threshold_stop_last_ns_[scope]=feedback.stamp_ns;return false;
    }
    threshold_stop_last_ns_[scope]=feedback.stamp_ns;
    return threshold_stop_last_ns_[scope]-threshold_stop_first_ns_[scope]>=ns(kThresholdStopDurationS);
  }
  void resetThresholdStopEvidence(int scope) {
    threshold_stop_reason_[scope].clear();threshold_stop_first_ns_[scope]=threshold_stop_last_ns_[scope]=0;
  }
  static double round6(double value){return std::round(value*1e6)/1e6;}
  static Json::Value array(const Config &q) {
    Json::Value out(Json::arrayValue);for(const double value:q)out.append(round6(value));return out;
  }
  static bool sane(const Config &q) {
    for(const double value:q)if(!std::isfinite(value)||std::abs(value)>6.3)return false;
    return true;
  }
  bool feedbackFresh(const Feedback &feedback,std::int64_t now) const {
    return feedback.seen&&feedback.stamp_ns<=now&&now-feedback.stamp_ns<=ns(model_.control().lowstate_hold_s);
  }
  static bool finite(const Config &values) {
    return std::all_of(values.begin(),values.end(),[](double value){return std::isfinite(value);});
  }
  bool gravityFresh(const Feedback &feedback,std::int64_t now) const {
    return feedback.gravity_required&&feedback.gravity_valid&&feedbackFresh(feedback,now)&&
      sane(feedback.q)&&finite(feedback.dq)&&finite(feedback.gravity_tau)&&finite(feedback.tau_est);
  }
  void applyGravityCommand(const Feedback &feedback,std::int64_t now,Output &out) const {
    const bool valid=gravityFresh(feedback,now);
    for(int i=kWaist;i<kJoints;++i) {
      const double limit=model_.control().torque_limit[i];
      double pd=out.kp[i]*(out.q[i]-feedback.q[i])-out.kd[i]*feedback.dq[i];
      if(!std::isfinite(pd)) {
        out.kp[i]=out.kd[i]=0;
        continue;
      }
      if(std::abs(pd)>limit) {
        const double scale=limit/std::abs(pd);
        out.kp[i]*=scale;
        out.kd[i]*=scale;
        pd*=scale;
      }
      const double low=std::max(-limit,std::min(0.0,-limit-pd));
      const double high=std::min(limit,std::max(0.0,limit-pd));
      if(valid)out.tau[i]=std::clamp(feedback.gravity_tau[i],low,high);
    }
  }
  bool statusFresh(const Conditions &c,std::int64_t now) const {
    const double max_age=regularOnly()?std::min(kRegularStatusFreshS,model_.control().status_stale_s):model_.control().status_stale_s;
    return c.status_seen&&c.status_ns>0&&now>=c.status_ns&&now-c.status_ns<=ns(max_age);
  }
  bool qualifiedAdmission() const {return admission_mode_==ArmAdmissionMode::Qualified;}
  bool integrationMeasuredCollisionCheck() const {
    return !qualifiedAdmission()&&model_.control().integration_measured_collision_check;
  }
  double nativeTorqueLimit(int joint) const {
    if(!qualifiedAdmission())return model_.control().torque_limit[joint];
    return joint>=kWaist&&(joint-kWaist)%kArm>=4?3.0:5.0;
  }
  double nativeTrackingLimit() const {
    return qualifiedAdmission()?kNativeTrackingLimit:model_.control().tracking_error_rad;
  }
  double bodyLegVelocityLimit() const {
    return qualifiedAdmission()?0.15:model_.control().integration_body_leg_velocity_rad_s;
  }
  double bodyLegDisplacementLimit() const {
    return qualifiedAdmission()?0.08:model_.control().integration_body_leg_displacement_rad;
  }
  double bodyRollPitchAbsoluteLimit() const {
    return qualifiedAdmission()?0.3:model_.control().integration_body_roll_pitch_absolute_rad;
  }
  double bodyRollPitchChangeLimit() const {
    return qualifiedAdmission()?0.05:model_.control().integration_body_roll_pitch_change_rad;
  }
  double bodyGyroNormLimit() const {
    return qualifiedAdmission()?0.35:model_.control().integration_body_gyro_norm_rad_s;
  }
  double jointVelocityViolationDuration() const {
    return kThresholdStopDurationS;
  }
  void resetJointVelocityEvidence() {
    joint_velocity_observation_ns_=0;
    joint_velocity_first_ns_.fill(0);joint_velocity_last_ns_.fill(0);
    joint_velocity_first_q_.fill(0);joint_velocity_last_q_.fill(0);
  }
  void updateJointVelocityEvidence(const Feedback &f,std::int64_t now) {
    if(!native_pd_||qualifiedAdmission()||state_==State::Releasing)return;
    if(!f.seen||f.stamp_ns<=0||f.stamp_ns>now||now-f.stamp_ns>ns(kNativeFreshS)) {
      resetJointVelocityEvidence();return;
    }
    if(f.stamp_ns<=joint_velocity_observation_ns_)return;
    if(joint_velocity_observation_ns_&&f.stamp_ns-joint_velocity_observation_ns_>ns(kNativeFreshS))
      resetJointVelocityEvidence();
    joint_velocity_observation_ns_=f.stamp_ns;
    for(int i=0;i<kJoints;++i) {
      if(!std::isfinite(f.dq[i])||std::abs(f.dq[i])<=model_.limits().max_joint_speed) {
        joint_velocity_first_ns_[i]=joint_velocity_last_ns_[i]=0;
        continue;
      }
      if(!joint_velocity_first_ns_[i]) {
        joint_velocity_first_ns_[i]=f.stamp_ns;joint_velocity_first_q_[i]=f.q[i];
      }
      joint_velocity_last_ns_[i]=f.stamp_ns;joint_velocity_last_q_[i]=f.q[i];
    }
  }
  bool jointVelocityViolationConfirmed(int joint) const {
    return joint_velocity_first_ns_[joint]>0&&joint_velocity_last_ns_[joint]>=joint_velocity_first_ns_[joint]&&
      joint_velocity_last_ns_[joint]-joint_velocity_first_ns_[joint]>=ns(jointVelocityViolationDuration());
  }
  Json::Value protectionLimits() const {
    Json::Value out(Json::objectValue);
    out["scope"]="stationary_native_pd";
    out["runtime_threshold_protection_enabled"]=model_.control().runtime_threshold_protection_enabled;
    out["admission_mode"]=qualifiedAdmission()?"qualified":"integration";
    out["body_leg_velocity_rad_s"]=bodyLegVelocityLimit();
    out["body_leg_displacement_rad"]=bodyLegDisplacementLimit();
    out["body_roll_pitch_absolute_rad"]=bodyRollPitchAbsoluteLimit();
    out["body_roll_pitch_change_rad"]=bodyRollPitchChangeLimit();
    out["body_gyro_norm_rad_s"]=bodyGyroNormLimit();out["body_guard_duration_s"]=kThresholdStopDurationS;
    out["threshold_stop_duration_s"]=kThresholdStopDurationS;
    out["engage_joint_velocity_rad_s"]=0.15;
    out["active_joint_velocity_rad_s"]=qualifiedAdmission()?0.15:model_.limits().max_joint_speed;
    out["active_joint_velocity_violation_s"]=jointVelocityViolationDuration();
    out["native_tracking_error_rad"]=nativeTrackingLimit();
    out["native_feedback_fresh_s"]=kNativeFreshS;out["native_pair_skew_s"]=0.005;
    out["native_torque_mismatch_nm"]=0.5;out["qualified_stable_s"]=kNativeStableS;
    out["requires_qualified_stability"]=qualifiedAdmission();
    out["anchor_limit_rad"]=qualifiedAdmission()?Json::Value(kNativeAnchorLimit):Json::Value();
    out["measured_collision_check_enabled"]=integrationMeasuredCollisionCheck();
    out["command_joint_speed_rad_s"]=model_.limits().max_joint_speed;
    out["start_tolerance_rad"]=model_.limits().start_tolerance;
    out["max_points"]=model_.limits().max_points;out["max_duration_s"]=model_.limits().max_duration_s;
    out["min_segment_s"]=model_.limits().min_segment_s;
    out["path_check_step_rad"]=model_.limits().max_check_step;
    out["status_stale_s"]=model_.control().status_stale_s;
    out["engage_s"]=model_.control().engage_s;out["release_s"]=model_.control().release_s;
    out["fast_release_s"]=model_.control().fast_release_s;
    out["native_zero_evidence_min_s"]=0.22;out["native_zero_evidence_min_frames"]=10;
    out["native_arrival_error_rad"]=std::min(0.01,model_.control().arrival_error_rad);
    out["arrival_wait_s"]=model_.control().arrival_wait_s;
    Config torque{},kp{},kd{},lower{},upper{};
    for(int i=0;i<kJoints;++i) {
      torque[i]=nativeTorqueLimit(i);kp[i]=model_.control().kp[i];
      kd[i]=i<kWaist?3.0:model_.control().kd[i];lower[i]=model_.lower(i);upper[i]=model_.upper(i);
    }
    out["native_torque_limits_nm"]=array(torque);out["native_kp_upper"]=array(kp);
    out["native_kd_upper"]=array(kd);out["joint_lower_rad"]=array(lower);out["joint_upper_rad"]=array(upper);
    const auto reference=sourceReferenceChangeLimits();Json::Value limits(Json::objectValue);
    limits["q_rad"]=reference.q_rad;limits["dq_rad_s"]=reference.dq_rad_s;
    limits["tau_nm"]=reference.tau_nm;limits["kp"]=reference.kp;limits["kd"]=reference.kd;
    out["source_reference_change_limits"]=limits;
    return out;
  }
  template<std::size_t N> static Json::Value snapshotArray(const std::array<double,N> &values) {
    Json::Value out(Json::arrayValue);
    for(const double value:values)out.append(std::isfinite(value)?Json::Value(value):Json::Value());
    return out;
  }
  void captureNativeFault(const std::string &reason,const Feedback &f,const Conditions &c,std::int64_t now) {
    if(!native_pd_||!fault_snapshot_.isNull())return;
    Json::Value snapshot(Json::objectValue);
    snapshot["reason"]=reason;snapshot["phase"]=stateName();snapshot["weight"]=weight_;
    snapshot["now_ns"]=Json::Int64(now);snapshot["feedback_stamp_ns"]=Json::Int64(f.stamp_ns);
    snapshot["native_stamp_ns"]=Json::Int64(f.native.stamp_ns);
    snapshot["status_stamp_ns"]=Json::Int64(c.status_ns);
    snapshot["q"]=snapshotArray(f.q);snapshot["dq"]=snapshotArray(f.dq);
    snapshot["tau_est"]=snapshotArray(f.tau_est);
    snapshot["leg_q"]=snapshotArray(f.leg_q);snapshot["leg_dq"]=snapshotArray(f.leg_dq);
    snapshot["imu_rpy"]=snapshotArray(f.imu_rpy);snapshot["imu_gyro"]=snapshotArray(f.imu_gyro);
    snapshot["anchor"]=snapshotArray(native_anchor_);snapshot["q_cmd"]=snapshotArray(q_cmd_);
    snapshot["leg_anchor"]=snapshotArray(native_leg_anchor_);snapshot["imu_rpy_anchor"]=snapshotArray(native_rpy_anchor_);
    snapshot["fsm_id"]=c.fsm_id;snapshot["fsm_mode"]=c.fsm_mode;
    snapshot["protection_limits"]=protectionLimits();
    Json::Value detail(Json::objectValue);
    if(reason=="body_leg_velocity")for(std::size_t i=0;i<f.leg_dq.size();++i) {
      if(std::abs(f.leg_dq[i])<=bodyLegVelocityLimit())continue;
      detail["field"]="leg_dq";detail["motor_index"]=static_cast<int>(i);
      detail["actual"]=f.leg_dq[i];detail["absolute_actual"]=std::abs(f.leg_dq[i]);
      detail["limit"]=bodyLegVelocityLimit();break;
    }
    if(reason=="body_leg_displacement")for(std::size_t i=0;i<f.leg_q.size();++i) {
      const double delta=std::abs(f.leg_q[i]-native_leg_anchor_[i]);
      if(delta<=bodyLegDisplacementLimit())continue;
      detail["field"]="leg_q_delta";detail["motor_index"]=static_cast<int>(i);
      detail["actual"]=f.leg_q[i];detail["anchor"]=native_leg_anchor_[i];detail["delta"]=delta;
      detail["limit"]=bodyLegDisplacementLimit();break;
    }
    if(reason=="body_attitude_invalid")for(std::size_t i=0;i<2;++i) {
      if(std::abs(f.imu_rpy[i])<=bodyRollPitchAbsoluteLimit())continue;
      detail["field"]="imu_rpy";detail["axis_index"]=static_cast<int>(i);
      detail["axis"]=i==0?"roll":"pitch";detail["actual"]=f.imu_rpy[i];
      detail["absolute_actual"]=std::abs(f.imu_rpy[i]);detail["limit"]=bodyRollPitchAbsoluteLimit();break;
    }
    if(reason=="body_attitude_changed")for(std::size_t i=0;i<2;++i) {
      constexpr double pi=3.14159265358979323846;
      const double delta=std::abs(std::remainder(f.imu_rpy[i]-native_rpy_anchor_[i],2*pi));
      if(delta<=bodyRollPitchChangeLimit())continue;
      detail["field"]="imu_rpy_delta";detail["axis_index"]=static_cast<int>(i);
      detail["axis"]=i==0?"roll":"pitch";detail["actual"]=f.imu_rpy[i];
      detail["anchor"]=native_rpy_anchor_[i];detail["delta"]=delta;detail["limit"]=bodyRollPitchChangeLimit();break;
    }
    if(reason=="body_angular_velocity") {
      const double norm=std::hypot(std::hypot(f.imu_gyro[0],f.imu_gyro[1]),f.imu_gyro[2]);
      detail["field"]="imu_gyro_norm";detail["actual"]=snapshotArray(f.imu_gyro);
      detail["norm"]=std::isfinite(norm)?Json::Value(norm):Json::Value();detail["limit"]=bodyGyroNormLimit();
    }
    if(reason=="joint_velocity_limit"||reason=="joint_velocity_not_stationary") {
      const double limit=reason=="joint_velocity_not_stationary"?0.15:
        (qualifiedAdmission()?0.15:model_.limits().max_joint_speed);
      for(int i=0;i<kJoints;++i) {
        if(std::abs(f.dq[i])<=limit)continue;
        if(!qualifiedAdmission()&&reason=="joint_velocity_limit"&&!jointVelocityViolationConfirmed(i))continue;
        detail["field"]="dq";detail["joint"]=model_.jointName(i);
        detail["joint_index"]=i;detail["motor_index"]=model_.firstMotor()+i;
        detail["actual"]=f.dq[i];detail["absolute_actual"]=std::abs(f.dq[i]);detail["limit"]=limit;
        const bool timed=!qualifiedAdmission()&&reason=="joint_velocity_limit";
        const auto first=timed?joint_velocity_first_ns_[i]:f.stamp_ns;
        const auto last=timed?joint_velocity_last_ns_[i]:f.stamp_ns;
        detail["first_source_stamp_ns"]=Json::Int64(first);detail["last_source_stamp_ns"]=Json::Int64(last);
        detail["duration_s"]=(last-first)*1e-9;
        detail["required_duration_s"]=timed?jointVelocityViolationDuration():0.0;
        if(timed) {
          detail["first_q"]=joint_velocity_first_q_[i];detail["last_q"]=joint_velocity_last_q_[i];
          if(last>first)detail["window_q_velocity_rad_s"]=
            (joint_velocity_last_q_[i]-joint_velocity_first_q_[i])/((last-first)*1e-9);
        }
        break;
      }
    }
    if(!detail.empty())snapshot["trigger"]=detail;
    fault_snapshot_=std::move(snapshot);
  }
  Control::ReferenceChangeLimits sourceReferenceChangeLimits() const {
    if(!qualifiedAdmission())return model_.control().integration_reference_limits;
    Control::ReferenceChangeLimits limits;
    limits.q_rad=kNativeReferenceQDrift;limits.dq_rad_s=kNativeReferenceDqDrift;
    limits.tau_nm=kNativeReferenceTauDrift;limits.kp=limits.kd=kNativeReferenceGainDrift;
    return limits;
  }
  Json::Value sourceReferenceChange(const Feedback &f) const {
    const auto limits=sourceReferenceChangeLimits();
    struct Field {const char *name;const Config *current,*baseline;double limit;};
    const std::array<Field,5> fields{{
      {"q",&f.native.q,&native_reference_.q,limits.q_rad},
      {"dq",&f.native.dq,&native_reference_.dq,limits.dq_rad_s},
      {"tau",&f.native.tau,&native_reference_.tau,limits.tau_nm},
      {"kp",&f.native.kp,&native_reference_.kp,limits.kp},
      {"kd",&f.native.kd,&native_reference_.kd,limits.kd}}};
    // These are source-reference tolerances relative to the frozen engagement
    // snapshot. They never retune output gains/FF or authorize measured motion.
    const int joints=qualifiedAdmission()?kJoints:kWaist;
    for(int i=0;i<joints;++i)for(const auto &field:fields) {
      const double baseline=(*field.baseline)[i],current=(*field.current)[i];
      const double delta=std::abs(current-baseline);
      if(delta<=field.limit)continue;
      Json::Value detail(Json::objectValue);
      detail["code"]="native_reference_changed";detail["joint"]=model_.jointName(i);
      detail["field"]=field.name;detail["baseline"]=baseline;detail["current"]=current;
      detail["delta"]=delta;detail["limit"]=field.limit;
      return detail;
    }
    return Json::Value();
  }
  std::string nativeReferenceProblem(const Feedback &f,std::int64_t now,const Config &anchor,
                                     Config &kp,Config &kd,Config &ff,bool active=false) const {
    // Qualification establishes that the native law matches the measured
    // holding torque at handover. Once Integration is driving an arm, the old
    // native arm target is no longer the law producing its measured torque.
    // Its live validity/gain bounds remain checked; output gains and FF stay frozen.
    const bool validate_native_law=!active||qualifiedAdmission();
    if(!f.seen||f.stamp_ns>now||now-f.stamp_ns>ns(kNativeFreshS))return "joint_state_stale";
    if(!f.body_seen)return "body_state_unavailable";
    double gyro_squared=0;
    for(std::size_t i=0;i<f.leg_q.size();++i) {
      if(!std::isfinite(f.leg_q[i])||!std::isfinite(f.leg_dq[i]))return "body_state_invalid";
      if(std::abs(f.leg_dq[i])>bodyLegVelocityLimit())return "body_leg_velocity";
    }
    for(std::size_t i=0;i<f.imu_rpy.size();++i) {
      if(!std::isfinite(f.imu_rpy[i])||!std::isfinite(f.imu_gyro[i]))return "body_state_invalid";
      if(i<2&&std::abs(f.imu_rpy[i])>bodyRollPitchAbsoluteLimit())return "body_attitude_invalid";
      gyro_squared+=f.imu_gyro[i]*f.imu_gyro[i];
    }
    if(!std::isfinite(gyro_squared)||gyro_squared>bodyGyroNormLimit()*bodyGyroNormLimit())return "body_angular_velocity";
    if(!f.native.seen)return "native_reference_unavailable";
    if(!f.native.valid)return "native_reference_invalid";
    if(f.native.stamp_ns>now||now-f.native.stamp_ns>ns(kNativeFreshS))return "native_reference_stale";
    if(std::abs(f.stamp_ns-f.native.stamp_ns)>ns(0.005))return "native_reference_unsynchronized";
    if(qualifiedAdmission()&&f.native.stable_for_ns<ns(kNativeStableS))
      return "native_reference_unstable";
    if(!sane(f.q)||!sane(f.native.q)||!sane(anchor))return "joint_state_invalid";
    if(!qualifiedAdmission()&&!model_.withinLimits(f.q,1e-6))return "joint_limit";
    for(int i=0;i<kJoints;++i) {
      const auto &reference=f.native;
      if(!std::isfinite(f.dq[i])||!std::isfinite(f.tau_est[i])||!std::isfinite(reference.dq[i])||
         !std::isfinite(reference.tau[i]))return "native_reference_invalid";
      const double speed_limit=active&&!qualifiedAdmission()?model_.limits().max_joint_speed:0.15;
      if(std::abs(f.dq[i])>speed_limit)
        return active?"joint_velocity_limit":"joint_velocity_not_stationary";
      const double kd_limit=i<kWaist?3.0:model_.control().kd[i];
      if(!std::isfinite(reference.kp[i])||reference.kp[i]<=0||reference.kp[i]>model_.control().kp[i]||
         !std::isfinite(reference.kd[i])||reference.kd[i]<=0||reference.kd[i]>kd_limit)
        return "native_gains_invalid";
      kp[i]=reference.kp[i];kd[i]=reference.kd[i];
      if(!qualifiedAdmission()&&std::abs(f.tau_est[i])>nativeTorqueLimit(i))return "measured_torque_limit";
      if(!validate_native_law)continue;
      // dq_out is exactly zero. This preserves the native law at q_cmd=anchor,
      // including native position-error and velocity-target holding torques.
      ff[i]=reference.tau[i]+kp[i]*(reference.q[i]-anchor[i])+kd[i]*reference.dq[i];
      const double predicted=reference.tau[i]+kp[i]*(reference.q[i]-f.q[i])+
        kd[i]*(reference.dq[i]-f.dq[i]);
      if(!std::isfinite(ff[i])||std::abs(ff[i])>nativeTorqueLimit(i))return "native_feedforward_limit";
      if(!std::isfinite(predicted)||std::abs(predicted)>nativeTorqueLimit(i))return "native_total_torque_limit";
      if(std::abs(predicted-f.tau_est[i])>0.5)return "native_torque_mismatch";
    }
    return "";
  }
  std::string stationaryOutputProblem(const Feedback &f,const Config &command) const {
    for(int i=0;i<kJoints;++i) {
      if(!std::isfinite(command[i]))return "joint_state_invalid";
      if(qualifiedAdmission()&&std::abs(command[i]-native_anchor_[i])>kNativeAnchorLimit+1e-9)
        return "stationary_anchor_limit";
      if(!qualifiedAdmission()&&(command[i]<model_.lower(i)-1e-6||command[i]>model_.upper(i)+1e-6))
        return "joint_limit";
      if(!std::isfinite(f.q[i])||std::abs(command[i]-f.q[i])>nativeTrackingLimit())
        return "stationary_tracking_error";
      const double predicted=native_tau_[i]+native_kp_[i]*(command[i]-f.q[i])-native_kd_[i]*f.dq[i];
      if(!std::isfinite(predicted)||std::abs(predicted)>nativeTorqueLimit(i))return "native_total_torque_limit";
    }
    return "";
  }
  std::string stationaryProblem(const Feedback &f,const Conditions &c,std::int64_t now) const {
    const auto operator_problem=blocked(c,now);
    if(!operator_problem.empty())return operator_problem;
    if(c.sink!=native_conditions_.sink||c.controller_state!=native_conditions_.controller_state||
       c.fsm_id!=native_conditions_.fsm_id||c.fsm_mode!=native_conditions_.fsm_mode)
      return "stationary_mode_changed";
    Config kp{},kd{},tau{};
    const auto reference_problem=nativeReferenceProblem(f,now,native_anchor_,kp,kd,tau,true);
    if(!reference_problem.empty())return reference_problem;
    // Waist remains held and is absent from client arm trajectories. Changes
    // to its source reference still mean that stationary ownership has changed.
    if(!sourceReferenceChange(f).isNull())return "native_reference_changed";
    for(std::size_t i=0;i<f.leg_q.size();++i)
      if(std::abs(f.leg_q[i]-native_leg_anchor_[i])>bodyLegDisplacementLimit())return "body_leg_displacement";
    constexpr double pi=3.14159265358979323846;
    for(std::size_t i=0;i<2;++i)
      if(std::abs(std::remainder(f.imu_rpy[i]-native_rpy_anchor_[i],2*pi))>bodyRollPitchChangeLimit())return "body_attitude_changed";
    return stationaryOutputProblem(f,q_cmd_);
  }
  // The official controller is the one driven and it is in a walking state.
  bool controllerWalking(const Conditions &c,std::int64_t now) const {
    return statusFresh(c,now)&&c.sink==static_cast<std::uint8_t>(SinkKind::Loco)&&
           c.controller_state==static_cast<std::uint8_t>(ControllerState::Walking);
  }
  bool regularOnly() const {return controller_policy_==ArmControllerPolicy::RegularReserved;}
  bool regularModeReserved(const Conditions &c,std::int64_t now) const {
    constexpr auto required=ArmRegularReserved|ArmVelocityInhibited;
    return controllerWalking(c,now)&&isRegularArmOperatingMode(c.fsm_id,c.fsm_mode)&&
           (c.fsm_mode==0||holdsArms())&&(c.flags&required)==required&&!(c.flags&Ready);
  }
  bool controllerArmReady(const Conditions &c,std::int64_t now) const {
    if(regularOnly())return regularModeReserved(c,now);
    return controllerWalking(c,now)||
      (statusFresh(c,now)&&c.sink==static_cast<std::uint8_t>(SinkKind::Loco)&&
       c.controller_state==static_cast<std::uint8_t>(ControllerState::ArmsOnly));
  }
  // Why new motion is refused and running motion stops, or empty.
  std::string blocked(const Conditions &c,std::int64_t now) const {
    if(c.takeover)return "manual_takeover";
    if(!statusFresh(c,now))return "";
    if(c.flags&(ManualLatched|RemoteActive))return "manual_takeover";
    if(c.flags&Paused)return "paused";
    if(regularOnly())return regularModeReserved(c,now)?"":"regular_mode_not_reserved";
    // ArmsOnly's Holding flag closes the velocity outlet, not the verified
    // stationary arm SDK. Operator pause and takeover above still take priority.
    if((c.flags&Holding)&&!(controllerArmReady(c,now)&&
       c.controller_state==static_cast<std::uint8_t>(ControllerState::ArmsOnly)))return "controller_not_ready";
    return "";
  }
  double trackingError(const Feedback &feedback) const {
    double worst=0;
    for(int i=native_pd_?0:kWaist;i<kJoints;++i)worst=std::max(worst,std::abs(q_cmd_[i]-feedback.q[i]));
    return worst;
  }

  static bool readTriple(const Json::Value &raw,std::array<double,3> &value) {
    if(!raw.isArray()||raw.size()!=3)return false;
    for(Json::ArrayIndex i=0;i<3;++i) {
      if(!raw[i].isNumeric()||!std::isfinite(raw[i].asDouble()))return false;
      value[i]=raw[i].asDouble();
    }
    return true;
  }

  static Json::Value triple(const std::array<double,3> &value) {
    Json::Value result(Json::arrayValue);
    for(double v:value)result.append(v);
    return result;
  }

  std::string parsePelvisTarget(const Json::Value &raw,const std::string &id,const std::string &owner,
                                std::optional<PelvisTarget> &target) const {
    if(raw.isNull())return "";
    if(!raw.isObject()||!raw["side"].isString()||!raw["speed_m_s"].isNumeric())
      return "invalid_pelvis_target";
    PelvisTarget out;
    out.id=id;out.owner=owner;
    const std::string side=raw["side"].asString();
    if(side!="left"&&side!="right")return "invalid_pelvis_target";
    out.side=side=="left"?0:1;
    out.speed=raw["speed_m_s"].asDouble();
    if(!(out.speed>0&&out.speed<=0.3)||!readTriple(raw["xyz"],out.xyz)||
       !readTriple(raw["waist_reference"],out.waist))return "invalid_pelvis_target";
    for(int i=0;i<kWaist;++i)
      if(out.waist[i]<model_.lower(i)||out.waist[i]>model_.upper(i))return "invalid_pelvis_target";
    if(!raw["rpy"].isNull()) {
      std::array<double,3> orientation{};
      if(!readTriple(raw["rpy"],orientation))return "invalid_pelvis_target";
      out.rpy=orientation;
    }
    target=out;
    return "";
  }

  static double orientationError(const Mat3 &a,const Mat3 &b) {
    double trace=0;
    for(int row=0;row<3;++row)
      for(int column=0;column<3;++column)trace+=a.m[row][column]*b.m[row][column];
    return std::acos(std::clamp((trace-1.0)/2.0,-1.0,1.0));
  }

  bool poseWithin(const PelvisTarget &target,const Config &q,double position,double angle) const {
    const auto arm=model_.arm(q,target.side);
    const Vec3 xyz{target.xyz[0],target.xyz[1],target.xyz[2]};
    if(!((arm.tool-xyz).norm()<=position))return false;
    if(!target.rpy)return true;
    const auto &rpy=*target.rpy;
    const auto desired=axisRotation({0,0,1},rpy[2])*axisRotation({0,1,0},rpy[1])*axisRotation({1,0,0},rpy[0]);
    return orientationError(arm.wrist_rotation,desired)<=angle;
  }

  bool waistDrift(const PelvisTarget &target,const Feedback &feedback,Config planned) const {
    std::copy(target.waist.begin(),target.waist.end(),planned.begin());
    const auto reference=model_.arm(planned,target.side);
    std::copy_n(feedback.q.begin(),kWaist,planned.begin());
    const auto actual=model_.arm(planned,target.side);
    return (reference.tool-actual.tool).norm()>kWaistPositionToleranceM||
      (target.rpy&&orientationError(reference.wrist_rotation,actual.wrist_rotation)>kWaistOrientationToleranceRad);
  }

  void requestCorrection(const Feedback &feedback,std::int64_t now) {
    if(!correction_deadline_)correction_deadline_=now+ns(kCorrectionDeadlineS);
    rate_=0;
    Config start=q_cmd_;
    std::copy_n(feedback.q.begin(),kWaist,start.begin());
    correction_job_=CorrectionJob{pose_->id,pose_->owner,pose_->side==0?"left":"right",
                                  ++correction_revision_,start,pose_->xyz,pose_->rpy,pose_->speed};
    correction_status_="solving";
  }

  void invalidateCorrection() {
    correction_job_.reset();
    correction_result_.reset();
    correction_deadline_=0;
  }

  void clearPose() {
    pose_.reset();
    invalidateCorrection();
    pose_move_deadline_=0;
    correction_count_=0;
  }

  void correctionFailed(const std::string &error,std::int64_t wall_ns) {
    finishActive("interrupted",error,wall_ns);
    beginRelease(model_.control().fast_release_s,error);
  }

  // Checks every trajectory must pass; fills the waypoints (the first is the
  // commanded pose) and their cumulative times.
  std::string admit(const Json::Value &request,std::vector<Config> &points,std::vector<double> &times,
                    Json::Value &detail,const PelvisTarget *target=nullptr) const {
    const auto &limits=model_.limits();
    const Json::Value &raw=request["points"],&dt=request["dt"],&start=request["start"];
    if(!raw.isArray()||raw.empty()||static_cast<int>(raw.size())>limits.max_points||
       !dt.isArray()||dt.size()!=raw.size()||!vector14(start))return "invalid_arm_trajectory";
    // The plan was made from the pose commanded at that moment; it must still be.
    for(int i=0;i<2*kArm;++i)if(std::abs(start[i].asDouble()-q_cmd_[kWaist+i])>limits.start_tolerance) {
      detail["joint"]=model_.jointName(kWaist+i);return "start_mismatch";
    }
    Config start_config=q_cmd_;
    if(target) {
      for(int i=0;i<kWaist;++i)
        if(target->waist[i]<model_.lower(i)||target->waist[i]>model_.upper(i))return "joint_limit";
      std::copy(target->waist.begin(),target->waist.end(),start_config.begin());
    }
    points.assign(1,start_config);times.assign(1,0.0);
    for(Json::ArrayIndex index=0;index<raw.size();++index) {
      if(!vector14(raw[index])||!dt[index].isNumeric()||!std::isfinite(dt[index].asDouble()))return "invalid_arm_trajectory";
      const double seconds=dt[index].asDouble();
      if(seconds<limits.min_segment_s-1e-9)return "invalid_arm_trajectory";
      Config q=start_config;
      for(int i=0;i<2*kArm;++i)q[kWaist+i]=raw[index][i].asDouble();
      detail["waypoint"]=static_cast<Json::UInt>(index);
      for(int i=kWaist;i<kJoints;++i) {
        if(target&&(i-kWaist)/kArm!=target->side&&std::abs(q[i]-start_config[i])>2e-6)
          return "inactive_arm_changed";
        if(native_pd_&&qualifiedAdmission()&&std::abs(q[i]-native_anchor_[i])>kNativeAnchorLimit+1e-9) {
          detail["joint"]=model_.jointName(i);return "stationary_anchor_limit";
        }
        if(q[i]<model_.lower(i)-1e-6||q[i]>model_.upper(i)+1e-6){detail["joint"]=model_.jointName(i);return "joint_limit";}
        if(std::abs(q[i]-points.back()[i])>limits.max_joint_speed*seconds+1e-6){detail["joint"]=model_.jointName(i);return "joint_speed";}
      }
      points.push_back(q);times.push_back(times.back()+seconds);
    }
    if(times.back()>limits.max_duration_s)return "arm_move_too_long";
    if(target&&!poseWithin(*target,points.back(),kWaistPositionToleranceM,kWaistOrientationToleranceRad))
      return "pose_target_mismatch";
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
    if(stopping_&&rate_<=0.0){state_=State::Holding;clearTrajectory();return;}
    tau_=std::min(total,tau_+dt*rate_);
    std::size_t segment=1;
    while(segment+1<times_.size()&&tau_>=times_[segment])++segment;
    const double span=times_[segment]-times_[segment-1];
    const double fraction=span>0?std::min(1.0,std::max(0.0,(tau_-times_[segment-1])/span)):1.0;
    // Last line of defence: no joint steps faster than the speed limit, whatever the clock did.
    const double step=model_.limits().max_joint_speed*std::max(dt,1e-4)*1.01+1e-9;
    bool arrived=tau_>=total;
    for(int i=kWaist;i<kJoints;++i) {
      const double wanted=points_[segment-1][i]+(points_[segment][i]-points_[segment-1][i])*fraction;
      q_cmd_[i]=std::min(std::max(wanted,q_cmd_[i]-step),q_cmd_[i]+step);
      if(std::abs(q_cmd_[i]-points_.back()[i])>1e-9)arrived=false;
    }
    if(!stopping_&&arrived) {
      // The command is at the last waypoint. The move is finished when the arm is.
      if(settle_since_<0)settle_since_=now;
      const double arrival_tolerance=native_pd_?std::min(0.01,model_.control().arrival_error_rad):model_.control().arrival_error_rad;
      const bool pose_reached=!pose_||(feedbackFresh(feedback,now)&&sane(feedback.q)&&
        poseWithin(*pose_,feedback.q,kFinalPositionToleranceM,kFinalOrientationToleranceRad));
      if(pose_reached&&(!model_.control().runtime_threshold_protection_enabled||
         (feedbackFresh(feedback,now)&&trackingError(feedback)<=arrival_tolerance))) {
        // A query for this move can arrive after another move has changed the arm.
        if(!active_.empty())records_.at(active_).result["final_q"]=
          feedbackFresh(feedback,now)&&sane(feedback.q)?array(feedback.q):Json::Value(Json::nullValue);
        finishActive("finished","arrived",wall_ns);state_=State::Holding;clearTrajectory();
        if(fault_=="tracking_error")fault_.clear();
      } else if(now-settle_since_>ns(model_.control().arrival_wait_s)) {
        // It never got there: stop commanding the target and hold where the arm is.
        const std::string reason=pose_reached||trackingError(feedback)>arrival_tolerance?
          "tracking_error":"pose_tolerance_exceeded";
        finishActive("interrupted",reason,wall_ns);
        for(int i=kWaist;i<kJoints;++i)q_cmd_[i]=feedback.q[i];
        state_=State::Holding;clearTrajectory();clearPose();over_since_=-1;fault_=reason;
        if(++resets_>=kTrackingResetLimit)beginRelease(model_.control().release_s,"arm_not_following");
      }
    }
  }

  void watchTracking(const Feedback &feedback,std::int64_t now,std::int64_t wall_ns) {
    if(!model_.control().runtime_threshold_protection_enabled||weight_<1.0||!feedbackFresh(feedback,now))return;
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
    if(now-over_since_<ns(kThresholdStopDurationS))return;
    // Something keeps the arm from its command: stop pushing and hold where it is.
    finishActive("interrupted","tracking_error",wall_ns);
    for(int i=kWaist;i<kJoints;++i)q_cmd_[i]=feedback.q[i];
    state_=State::Holding;clearTrajectory();over_since_=-1;
    clearPose();
    fault_="tracking_error";
    if(++resets_>=kTrackingResetLimit)beginRelease(model_.control().release_s,"arm_not_following");
  }

  void beginRelease(double duration,const std::string &fault) {
    state_=State::Releasing;release_duration_=duration;
    tail_ticks_=native_pd_||regularOnly()?
      std::max(kReleaseTailTicks,static_cast<int>(std::ceil(0.22*model_.control().rate_hz))+1):kReleaseTailTicks;
    handback_zero_ns_=0;
    clearTrajectory();
    clearPose();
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
  const ArmAdmissionMode admission_mode_;
  const ArmControllerPolicy controller_policy_;
  bool handback_pending_{false},handback_confirmed_{false};
  NativeHandbackEvidence handback_evidence_;
  std::int64_t handback_zero_ns_{0};
  bool native_pd_{false};
  Config native_anchor_{},native_kp_{},native_kd_{},native_tau_{};
  NativeArmReference native_reference_;
  Json::Value source_reference_change_detail_;
  Json::Value fault_snapshot_;
  std::int64_t joint_velocity_observation_ns_{0};
  std::array<std::int64_t,kJoints> joint_velocity_first_ns_{},joint_velocity_last_ns_{};
  Config joint_velocity_first_q_{},joint_velocity_last_q_{};
  std::array<std::string,2> threshold_stop_reason_{};
  std::array<std::int64_t,2> threshold_stop_first_ns_{},threshold_stop_last_ns_{};
  std::array<std::optional<PathClearance>,2> measured_clearance_;
  Conditions native_conditions_;
  std::array<double,12> native_leg_anchor_{};
  std::array<double,3> native_rpy_anchor_{};
  State state_{State::Released};
  double weight_{0},release_duration_{1},tau_{0},rate_{0};
  int tail_ticks_{0},resets_{0};
  bool stopping_{false};
  Config q_cmd_{};
  Config last_feedforward_{};
  std::optional<PelvisTarget> pose_;
  std::optional<CorrectionJob> correction_job_;
  std::optional<std::pair<CorrectionJob,Json::Value>> correction_result_;
  std::string correction_status_;
  std::uint64_t correction_revision_{0};
  std::int64_t correction_deadline_{0};
  std::int64_t pose_move_deadline_{0};
  int correction_count_{0};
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
