#include "navigation_bridge/arm_outlet_core.hpp"
#include <iostream>
#include <functional>

using namespace navigation_bridge;
using namespace navigation_bridge::arm;
namespace {
int checks=0;
void check(bool value,const std::string &description){++checks;if(!value)throw std::runtime_error(description);}
constexpr std::int64_t kMs=1000000,kS=1000000000;
constexpr std::int64_t kTick=20*kMs;

// A robot whose arm joints follow the published command exactly, or stay put.
struct Rig {
  const Model &model;
  ArmOutletCore core;
  Feedback feedback;
  Conditions conditions;
  std::int64_t now{100*kS},wall{5000};
  bool follow{true},feedback_alive{true},status_alive{true},native_alive{true};
  bool simulate_native_dynamics{false},native_arm_reference_follows{false};
  bool publication_succeeds{true};
  Output last;
  double fastest{0},largest_weight_step{0};
  int published{0};
  explicit Rig(const Model &m,ArmAdmissionMode admission_mode=ArmAdmissionMode::Qualified,
               ArmControllerPolicy controller_policy=ArmControllerPolicy::Legacy)
    : model(m),core(m,admission_mode,controller_policy) {
    feedback.seen=true;feedback.stamp_ns=now;
    conditions.status_seen=true;conditions.status_ns=now;
    conditions.flags=Fusion|Ready;
    conditions.sink=static_cast<std::uint8_t>(SinkKind::Loco);
    conditions.controller_state=static_cast<std::uint8_t>(ControllerState::Walking);
    conditions.fsm_id=500;
    feedback.q[6]=0.3;feedback.q[13]=0.3;
  }
  void tick(int count=1) {
    for(int i=0;i<count;++i) {
      now+=kTick;wall+=kTick;
      if(feedback_alive)feedback.stamp_ns=now;
      if(native_alive)feedback.native.stamp_ns=now;
      if(status_alive)conditions.status_ns=now;
      const Output out=core.tick(feedback,conditions,now,wall);
      core.publicationResult(out,publication_succeeds,now,wall);
      if(out.publish) {
        if(last.publish) {
          for(int j=0;j<kJoints;++j)fastest=std::max(fastest,std::abs(out.q[j]-last.q[j])/0.02);
          largest_weight_step=std::max(largest_weight_step,std::abs(out.weight-last.weight));
        }
        ++published;
        if(follow)for(int j=kWaist;j<kJoints;++j) {
          const double previous=feedback.q[j];feedback.q[j]=out.q[j];
          if(simulate_native_dynamics)feedback.dq[j]=(feedback.q[j]-previous)/0.02;
        }
        if(simulate_native_dynamics&&out.native_pd)for(int j=0;j<kJoints;++j) {
          // The estimate belongs to the SDK law actually driving the measured
          // arm, not to the official controller's now-unused arm target.
          feedback.tau_est[j]=out.tau[j]+out.kp[j]*(out.q[j]-feedback.q[j])-out.kd[j]*feedback.dq[j];
          if(native_arm_reference_follows&&j>=kWaist) {
            feedback.native.q[j]=feedback.q[j];feedback.native.dq[j]=feedback.dq[j];
            feedback.native.tau[j]=feedback.tau_est[j];
          }
        }
      }
      last=out;
    }
  }
  void seconds(double value){tick(static_cast<int>(std::ceil(value/0.02)));}
  bool engage() {
    const auto reply=core.engage(feedback,conditions,now);
    if(!reply["accepted"].asBool())return false;
    seconds(model.control().engage_s+0.1);
    return core.state()==ArmOutletCore::State::Holding;
  }
  // A move of the left elbow (joint 6) and the right elbow (joint 13) by `delta`, in `steps` waypoints.
  Json::Value request(const std::string &id,double delta,double seconds_total,int steps=4,const std::string &owner="alice") const {
    Json::Value value(Json::objectValue);
    value["v"]=1;value["op"]="move";value["id"]=id;value["owner"]=owner;value["reason"]="test";
    value["start"]=Json::Value(Json::arrayValue);value["points"]=Json::Value(Json::arrayValue);value["dt"]=Json::Value(Json::arrayValue);
    const Config &from=core.command();
    for(int i=kWaist;i<kJoints;++i)value["start"].append(from[i]);
    for(int step=1;step<=steps;++step) {
      Json::Value point(Json::arrayValue);
      for(int i=kWaist;i<kJoints;++i)point.append(from[i]+((i==6||i==13)?delta*step/steps:0.0));
      value["points"].append(point);value["dt"].append(seconds_total/steps);
    }
    return value;
  }
  Json::Value move(const Json::Value &value){return core.move(value,feedback,conditions,now,wall);}
};
void stationary(Rig &rig) {
  rig.conditions.controller_state=static_cast<std::uint8_t>(ControllerState::ArmsOnly);
  rig.conditions.fsm_id=802;rig.conditions.fsm_mode=0;
  rig.conditions.flags=Fusion|Holding;  // the body velocity outlet stays closed
  rig.feedback.body_seen=true;
  auto &reference=rig.feedback.native;
  reference.seen=true;reference.valid=true;reference.stamp_ns=rig.now;
  reference.stable_for_ns=25*kS;
  for(int i=0;i<kJoints;++i) {
    reference.q[i]=rig.feedback.q[i]+0.01;reference.dq[i]=0.02;
    reference.kp[i]=5.0;reference.kd[i]=0.2;reference.tau[i]=0.05;
    rig.feedback.tau_est[i]=0.104;  // native PD at the measured pose, not just its tau field
  }
}
}

void testPelvisAndGravity(const Model &model) {
  {  // Run the admitted arm path independently of changes in waist position.
    auto pelvisMove = [&model](const Rig &rig, const std::string &id, double elbow = 0.45) {
      auto move = rig.request(id, 0.0, 1.0, 1);
      move["points"][0][3] = elbow;
      Config desired = rig.core.command();
      desired[6] = elbow;
      const auto hand = model.arm(desired, 0);
      const auto &rotation = hand.wrist_rotation.m;
      auto &target = move["pelvis_target"];
      target["side"] = "left";
      target["speed_m_s"] = 0.15;
      for (double coordinate : {hand.tool.x, hand.tool.y, hand.tool.z}) target["xyz"].append(coordinate);
      target["rpy"].append(std::atan2(rotation[2][1], rotation[2][2]));
      target["rpy"].append(std::atan2(-rotation[2][0], std::hypot(rotation[2][1], rotation[2][2])));
      target["rpy"].append(std::atan2(rotation[1][0], rotation[0][0]));
      for (int axis = 0; axis < kWaist; ++axis) target["waist_reference"].append(desired[axis]);
      return move;
    };
    Rig rig(model, ArmAdmissionMode::Integration, ArmControllerPolicy::RegularReserved);
    rig.conditions.fsm_id = 501;
    rig.conditions.flags = Fusion | Holding | ArmRegularReserved | ArmVelocityInhibited;
    check(rig.engage(), "engage in official regular mode for a six-dimensional goal");

    auto stale = pelvisMove(rig, "stale");
    rig.feedback.stamp_ns = rig.now - kS;
    check(rig.move(stale)["error"] == "joint_state_unavailable",
          "waist-independent execution still requires fresh admission feedback");
    rig.tick();

    auto inconsistent = pelvisMove(rig, "inconsistent");
    inconsistent["pelvis_target"]["xyz"][0] = 0.90;
    check(rig.move(inconsistent)["error"] == "pose_target_mismatch",
          "trajectory endpoint still must match the planned pose");

    const auto move = pelvisMove(rig, "pelvis");
    rig.feedback.q[0] = 0.08;
    check(rig.move(move)["accepted"].asBool(),
          "a change from the planned waist angles permits a valid arm trajectory");
    rig.feedback.q[0] = 0.25;
    rig.seconds(0.25);
    check(rig.last.q[6] > 0.3 && rig.core.query("pelvis")["status"] == "executing" &&
          rig.last.q[0] == 0.0,
          "waist drift continues the planned arm joints and does not change the waist command");
    rig.seconds(1.5);
    const auto finished = rig.core.query("pelvis");
    const auto measured = model.arm(rig.feedback.q, 0);
    auto commanded = rig.feedback.q;
    commanded[0] = 0.0;
    const auto planned = model.arm(commanded, 0);
    check((measured.tool - planned.tool).norm() > 0.02 &&
          finished["status"] == "finished" && finished["final_q"][0].asDouble() == 0.25 &&
          std::abs(finished["final_q"][6].asDouble() - 0.45) < 0.005 &&
          std::abs(rig.last.q[6] - 0.45) < 1e-9,
          "the joint path finishes and records the full measured pose after more than 2 cm waist-induced error");
    const auto held = rig.core.command();
    rig.feedback.q[0] = -0.16;
    rig.seconds(2.2);
    check(rig.core.state() == ArmOutletCore::State::Holding && rig.core.command() == held &&
          rig.core.fault().empty() && rig.core.query("pelvis") == finished,
          "waist drift during hold neither restarts motion nor changes the final receipt");

    check(rig.move(pelvisMove(rig, "cancel", 0.34))["accepted"].asBool(),
          "accept another arm move after a waist change");
    rig.tick();
    check(rig.core.cancel("alice", "cancel", "test", rig.wall)["cancelled"].asBool(),
          "operator can still cancel the original trajectory");
    rig.seconds(0.5);
    check(rig.core.state() == ArmOutletCore::State::Holding &&
          rig.core.query("cancel")["status"] == "cancelled",
          "cancelled trajectory remains closed despite a persistent waist offset");

    check(rig.move(pelvisMove(rig, "takeover"))["accepted"].asBool(),
          "engage a trajectory for the operator-priority check");
    rig.conditions.takeover = true;
    rig.tick();
    check(rig.core.query("takeover")["reason"] == "manual_takeover" &&
          rig.core.state() == ArmOutletCore::State::Releasing,
          "operator takeover retains priority in the new arm path");
  }
  {  // Required gravity support blends through the existing regular mode command.
    Rig rig(model);
    rig.feedback.gravity_required=true;
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="gravity_feedback_invalid",
          "refuse regular takeover without an active gravity model");
    rig.feedback.gravity_valid=true;
    rig.feedback.gravity_tau[0]=2.0;  // Not an arm joint.
    rig.feedback.gravity_tau[3]=3.0;
    check(rig.engage()&&rig.last.tau[0]==0.0&&rig.last.tau[3]==3.0,
          "regular torque includes arm gravity only");
    rig.follow=false;
    rig.feedback.q[3]-=(model.control().torque_limit[3]-1.0)/model.control().kp[3];
    rig.tick();
    check(std::abs(rig.last.tau[3]-1.0)<1e-8,"feedforward respects remaining PD torque headroom");
    rig.feedback.q[3]-=0.10;
    rig.tick();
    const double torque=rig.last.kp[3]*(rig.last.q[3]-rig.feedback.q[3])+rig.last.tau[3];
    check(std::abs(torque-model.control().torque_limit[3])<1e-8&&
          rig.last.kp[3]<model.control().kp[3]&&rig.last.kd[3]<model.control().kd[3],
          "output limits total torque when the nominal PD term alone exceeds its rating");
    rig.feedback.gravity_valid=false;
    rig.tick();
    check(rig.core.status(rig.feedback,rig.conditions,rig.now)["fault"]=="gravity_feedback_invalid"&&
          rig.core.state()==ArmOutletCore::State::Releasing&&rig.last.tau[3]==0.0,
          "invalid dynamics interrupts and releases without publishing invalid torque");
  }
  {  // An isolated estimated torque spike is tolerated, a sustained overload hands back.
    Rig rig(model);
    rig.feedback.gravity_required=rig.feedback.gravity_valid=true;
    check(rig.engage(),"engaged for measured torque watchdog");
    rig.feedback.tau_est[3]=model.control().torque_limit[3]+1.0;
    rig.seconds(0.2);
    check(rig.core.state()==ArmOutletCore::State::Holding,"measured torque spike does not release");
    rig.feedback.tau_est[3]=0;
    rig.tick();
    rig.feedback.tau_est[3]=-model.control().torque_limit[3]-1.0;
    rig.seconds(0.48);
    check(rig.core.state()==ArmOutletCore::State::Holding,"measured torque timer restarts after recovery");
    rig.seconds(0.08);
    check(rig.core.state()==ArmOutletCore::State::Releasing&&rig.core.fault()=="measured_torque_limit",
          "sustained measured overtorque triggers handback");
  }
}

void testCompletion(const Model &model,const Json::Value &model_data) {
  {  // Completion remains measured even when optional runtime guards are off.
    auto no_guard_data=model_data;
    no_guard_data["control"]["runtime_threshold_protection_enabled"]=false;
    const Model no_guards(no_guard_data,"rubber_hand");
    Rig immobile(no_guards);
    check(immobile.engage(),"engaged without optional runtime thresholds");
    immobile.follow=false;
    check(immobile.move(immobile.request("unfollowed-small",0.04,0.4))["accepted"].asBool(),
          "short ordinary move is admitted without runtime guards");
    immobile.seconds(0.9);
    check(immobile.core.query("unfollowed-small")["status"]=="executing",
          "a .04 rad command cannot finish at the unchanged pose inside the old .1 rad tolerance");
    immobile.seconds(model.control().arrival_wait_s);
    check(immobile.core.query("unfollowed-small")["status"]=="interrupted"&&
          !immobile.core.query("unfollowed-small")["ok"].asBool(),
          "disabled optional guards do not turn an arrival timeout into success");

    Rig moving(no_guards);
    check(moving.engage(),"engaged for measured settling");
    check(moving.move(moving.request("settling",0.04,0.4))["accepted"].asBool(),"settling move admitted");
    moving.feedback.dq[6]=0.051;
    moving.seconds(0.9);
    check(moving.core.query("settling")["status"]=="executing",
          "matching measured positions with nonzero joint speed are not completed");
    moving.feedback.dq[6]=0.0;moving.tick(4);
    check(moving.core.query("settling")["status"]=="executing","settling needs sustained feedback");
    moving.feedback.dq[6]=0.06;moving.tick();
    moving.feedback.dq[6]=0.0;moving.tick(4);
    check(moving.core.query("settling")["status"]=="executing","renewed motion resets the settle window");
    moving.tick(3);
    check(moving.core.query("settling")["status"]=="finished"&&
          moving.core.query("settling")["final_q"].size()==17,
          "fresh low-speed feedback at the endpoint completes the action and records the measured joints");
  }
  {  // One cached sample cannot establish that an arm has remained still.
    Rig rig(model);
    check(rig.engage(),"engaged for arrival sample freshness");
    const auto request=rig.request("sampled",0.04,0.4);
    const double target=request["points"][3][3].asDouble();
    check(rig.move(request)["accepted"].asBool(),"sampled move admitted");
    for(int count=0;count<100&&std::abs(rig.core.command()[6]-target)>1e-9;++count)rig.tick();
    rig.feedback_alive=false;rig.tick(4);
    check(rig.core.query("sampled")["status"]=="executing",
          "re-reading a single still-fresh endpoint sample cannot satisfy the settling interval");
    rig.feedback_alive=true;rig.tick(6);
    check(rig.core.query("sampled")["status"]=="finished","new samples establish the settling interval");
    auto fresh=rig.core.status(rig.feedback,rig.conditions,rig.now);
    check(fresh["dq"].size()==17&&fresh["dq"][6].asDouble()==0.0,
          "fresh measured velocities are available for a normal handback guard");
    rig.feedback.stamp_ns=rig.now-kS;
    check(!rig.core.status(rig.feedback,rig.conditions,rig.now).isMember("dq"),
          "stale joint velocities are never exposed as fresh handback evidence");

    Rig takeover(model);
    check(takeover.engage(),"engaged for arrival-window takeover");
    check(takeover.move(takeover.request("takeover-at-end",0.04,0.4))["accepted"].asBool(),
          "takeover-window move admitted");
    takeover.feedback.dq[6]=0.051;takeover.seconds(0.9);
    takeover.conditions.takeover=true;takeover.tick();
    check(takeover.core.query("takeover-at-end")["status"]=="interrupted"&&
          takeover.core.query("takeover-at-end")["reason"]=="manual_takeover",
          "operator takeover outranks completion while waiting for settled feedback");
  }
}

int main(int argc,char **argv) {
  const bool pelvis_only=argc==3&&std::string(argv[2])=="--pelvis-and-gravity-only";
  const bool completion_only=argc==3&&std::string(argv[2])=="--completion-only";
  if(argc!=2&&!pelvis_only&&!completion_only){std::cerr<<"usage: test_arm_outlet_core MODEL.json [--pelvis-and-gravity-only|--completion-only]\n";return 2;}
  const Model model=Model::load(argv[1],"rubber_hand");
  testPelvisAndGravity(model);
  if(pelvis_only) {
    std::cout<<"pelvis and gravity checks="<<checks<<"\n";
    return 0;
  }
  std::ifstream model_stream(argv[1]);Json::Value model_data;Json::CharReaderBuilder builder;std::string errors;
  if(!Json::parseFromStream(builder,model_stream,&model_data,&errors))throw std::runtime_error(errors);
  testCompletion(model,model_data);
  if(completion_only) {std::cout<<"arm completion checks="<<checks<<"\n";return 0;}
  model_data["control"]["integration_measured_collision_check"]=true;
  const Model monitored_model(model_data,"rubber_hand");
  model_data["control"]["integration_measured_collision_check"]=false;
  const Model planned_only_model(model_data,"rubber_hand");
  const double limit=model.limits().max_joint_speed;

  {  // The hardware policy needs both velocity inhibition and verified regular mode.
    Rig rig(model,ArmAdmissionMode::Qualified,ArmControllerPolicy::RegularReserved);
    check(!rig.core.handbackConfirmed(),"idle startup does not claim a published handback");
    check(!rig.core.recover(rig.feedback,rig.now),"the regular-only outlet cannot recover using positive arm weight");
    check(!rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),"FSM 500 cannot bypass the reservation");
    stationary(rig);
    rig.conditions.flags|=ArmRegularReserved|ArmVelocityInhibited;
    check(!rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),"FSM 802 is rejected even with reservation flags");
    rig.conditions.controller_state=static_cast<std::uint8_t>(ControllerState::Walking);
    rig.conditions.fsm_id=501;rig.conditions.fsm_mode=1;
    check(!rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),"initial engagement requires 501/0");
    rig.conditions.fsm_mode=0;
    rig.conditions.flags=Fusion|Holding|ArmRegularReserved;
    check(!rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),"the arm reservation alone is insufficient");
    rig.conditions.flags=Fusion|Holding|ArmVelocityInhibited;
    check(!rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),"velocity inhibition alone is insufficient");
    rig.conditions.flags|=ArmRegularReserved;
    rig.conditions.flags|=Ready;
    check(!rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),"velocity Ready cannot overlap the reservation");
    rig.conditions.flags&=~Ready;
    rig.conditions.status_ns=rig.now-251*kMs;
    check(!rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),"stale reservations are rejected");
    rig.conditions.status_ns=rig.now;
    rig.conditions.flags|=Paused;
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="paused","operator pause outranks the arm reservation");
    rig.conditions.flags&=~Paused;
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),"a 501/0 reservation admits engagement");
    rig.tick();
    rig.conditions.fsm_mode=1;
    rig.seconds(model.control().engage_s+0.1);
    check(rig.core.state()==ArmOutletCore::State::Holding&&!rig.core.nativePdActive(),
          "changing to 501/1 during weight ramp retains arm control");
    const auto status=rig.core.status(rig.feedback,rig.conditions,rig.now);
    check(status["controller"]["arm_regular_reserved"].asBool()&&status["controller"]["arm_sdk_available"].asBool()&&
          !status["handback_confirmed"].asBool(),
          "status reports the verified reservation and that handback is pending");
    check(rig.move(rig.request("regular_success",0.02,1.0))["accepted"].asBool(),"the reserved arm move is accepted");
    rig.seconds(2.0);
    check(rig.core.query("regular_success")["status"]=="finished","reserved motion uses measured completion");
    check(rig.core.release("alice","operator_release",false,rig.wall)["accepted"].asBool(),"release is accepted");
    rig.seconds(model.control().release_s+0.15);
    check(!rig.core.handbackConfirmed(),"handback confirmation waits for a sustained zero-weight tail");
    rig.seconds(0.3);
    check(rig.core.handbackConfirmed()&&!rig.last.publish&&rig.core.fault().empty(),
          "successful zero-weight publication precedes released state");
    check(!rig.core.status(rig.feedback,rig.conditions,rig.now)["controller"]["arm_sdk_available"].asBool()&&
          !rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),
          "handed-back arms cannot reengage on the previous 501/1 readback");
  }
  {  // A direct caller cannot bypass an expired reservation by reusing engagement.
    Rig rig(model,ArmAdmissionMode::Qualified,ArmControllerPolicy::RegularReserved);
    rig.conditions.fsm_id=501;rig.conditions.flags=Fusion|Holding|ArmRegularReserved|ArmVelocityInhibited;
    check(rig.engage(),"take the arms under reservation");
    rig.conditions.fsm_mode=1;
    rig.conditions.flags&=~ArmRegularReserved;
    check(!rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),
          "existing engagement cannot bypass reservation admission");
    check(!rig.move(rig.request("reservation_lost",0.02,1.0))["accepted"].asBool(),"direct moves need a current reservation");
    rig.tick();
    check(rig.core.state()==ArmOutletCore::State::Releasing&&rig.core.fault()=="regular_mode_not_reserved",
          "reservation loss starts handback even while idle");
    rig.publication_succeeds=false;
    rig.seconds(0.3);
    rig.publication_succeeds=true;
    rig.seconds(0.3);
    check(rig.core.state()==ArmOutletCore::State::Released&&!rig.core.handbackConfirmed(),
          "failed release publication never reports confirmed handback");
    rig.conditions.flags|=ArmRegularReserved;
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="arm_handback_unconfirmed",
          "a new session cannot hide the previous failed handback");
  }
  {  // A new, unqualified submode still interrupts a trajectory under reservation.
    Rig rig(model,ArmAdmissionMode::Qualified,ArmControllerPolicy::RegularReserved);
    rig.conditions.fsm_id=501;rig.conditions.flags=Fusion|Holding|ArmRegularReserved|ArmVelocityInhibited;
    check(rig.engage(),"take the arms before changing submode");
    rig.conditions.fsm_mode=1;
    check(rig.move(rig.request("submode_lost",0.02,1.0))["accepted"].asBool(),"start a reserved move in 501/1");
    rig.conditions.fsm_mode=2;
    rig.tick();
    check(rig.core.state()==ArmOutletCore::State::Releasing&&rig.core.fault()=="regular_mode_not_reserved"&&
          rig.core.query("submode_lost")["status"]=="interrupted","an unsupported submode interrupts the move");
  }
  {  // Loss of IPC and local shutdown keep their fault through a confirmed release.
    Rig rig(model,ArmAdmissionMode::Qualified,ArmControllerPolicy::RegularReserved);
    rig.conditions.fsm_id=501;rig.conditions.flags=Fusion|Holding|ArmRegularReserved|ArmVelocityInhibited;
    check(rig.engage(),"take the arms before status loss");
    rig.status_alive=false;
    rig.seconds(0.8);
    check(rig.core.handbackConfirmed()&&rig.core.fault()=="controller_status_lost","stale IPC releases with a fault");
    rig.status_alive=true;rig.tick();
    check(rig.engage(),"new session after verified handback and restored IPC");
    rig.core.release("alice","operator_release",false,rig.wall);
    rig.core.shutdown(rig.wall);
    rig.seconds(model.control().release_s+0.5);
    check(rig.core.handbackConfirmed()&&rig.core.fault()=="arm_outlet_stopping","shutdown suppresses a clean-release result");
    check(rig.engage(),"start a new session before a local handheld interrupt");
    rig.core.release("alice","operator_release",false,rig.wall);
    rig.conditions.takeover=true;
    rig.tick();
    rig.conditions.takeover=false;
    rig.seconds(model.control().fast_release_s+0.5);
    check(rig.core.handbackConfirmed()&&rig.core.fault()=="manual_takeover",
          "handheld input during release is recorded even after it becomes neutral");
  }

  {  // ---- taking the arms -------------------------------------------------
    Rig rig(model);
    rig.feedback.q[0]=-0.1;
    rig.tick(3);
    check(!rig.last.publish&&rig.published==0&&!rig.core.holdsArms(),"a released outlet publishes nothing");
    auto reply=rig.core.engage(rig.feedback,rig.conditions,rig.now);
    check(reply["accepted"].asBool()&&rig.core.state()==ArmOutletCore::State::Engaging,"engage accepted");
    rig.tick();
    check(rig.last.publish&&rig.last.weight>0&&rig.last.weight<0.05,"the weight starts near zero");
    for(int i=0;i<kJoints;++i)check(rig.last.q[i]==rig.feedback.q[i],"the first command is the measured pose, waist included");
    rig.seconds(model.control().engage_s+0.1);
    check(rig.core.state()==ArmOutletCore::State::Holding&&rig.last.weight==1.0,"the weight reaches one and the arms are held");
    check(rig.largest_weight_step<=0.021/model.control().engage_s+1e-9,"the weight is blended in, never stepped");
    check(rig.fastest==0,"taking the arms moves no joint");
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["already_engaged"].asBool(),"engaging twice is harmless");
    const auto status=rig.core.status(rig.feedback,rig.conditions,rig.now);
    check(status["state"]=="holding"&&status["engaged"].asBool()&&status["hold"]=="none"&&
          status["controller"]["walking"].asBool()&&status["end_effector"]=="rubber_hand"&&status["q_cmd"].size()==17,
          "status reports the held state");
  }
  {  // ---- conditions that refuse taking the arms ---------------------------
    Rig rig(model);
    rig.conditions.controller_state=static_cast<std::uint8_t>(ControllerState::NotWalking);
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="controller_not_ready","official controller not walking");
    rig.conditions.controller_state=static_cast<std::uint8_t>(ControllerState::Walking);
    rig.conditions.sink=static_cast<std::uint8_t>(SinkKind::Stick);
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="controller_not_ready","the custom controller owns the arms");
    rig.conditions.sink=static_cast<std::uint8_t>(SinkKind::Loco);
    rig.conditions.status_ns=rig.now-3*kS;
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="controller_not_ready","no fresh outlet status");
    rig.conditions.status_ns=rig.now;
    rig.conditions.takeover=true;
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="manual_takeover","handheld input");
    rig.conditions.takeover=false;rig.conditions.flags=Fusion|Paused;
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="paused","software pause");
    rig.conditions.flags=Fusion|Ready;
    rig.feedback.stamp_ns=rig.now-200*kMs;
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="joint_state_unavailable","stale joint state");
    rig.feedback.stamp_ns=rig.now;rig.feedback.q[4]=std::nan("");
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="joint_state_invalid","non-finite joint state");
    check(!rig.core.holdsArms(),"no refusal takes the arms");
  }
  {  // ---- verified stationary arm SDK, without a walking claim ----------------
    Rig rig(model);stationary(rig);
    auto status=rig.core.status(rig.feedback,rig.conditions,rig.now);
    check(!status["controller"]["walking"].asBool()&&status["controller"]["arm_sdk_available"].asBool()&&
          status["controller"]["scope"]=="stationary"&&status["hold"]=="none",
          "ArmsOnly reports stationary arm capability while body velocity remains unavailable");
    check(rig.engage(),"stationary arm SDK can hold the measured posture despite velocity Holding");
    check(rig.fastest==0&&rig.last.weight==1.0,"stationary engagement changes weight without moving joints");
    check(rig.move(rig.request("stationary",0.02,1.0))["accepted"].asBool(),"stationary arm move accepted");
    rig.seconds(2.0);
    check(rig.core.query("stationary")["status"]=="finished"&&rig.core.state()==ArmOutletCore::State::Holding,
          "stationary arm trajectory finishes against measured feedback");
    status=rig.core.status(rig.feedback,rig.conditions,rig.now);
    check(!status["controller"]["walking"].asBool()&&status["controller"]["state"]=="arms_only"&&
          status["controller"]["arm_sdk_available"].asBool(),"arm movement never changes the walking report");
  }
  {  // ---- ArmsOnly does not bypass any other admission protection -------------
    Rig rig(model);stationary(rig);
    for(const auto sink:{SinkKind::None,SinkKind::Stick}) {
      rig.conditions.sink=static_cast<std::uint8_t>(sink);
      check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="controller_not_ready",
            "ArmsOnly requires the official locomotion sink");
    }
    rig.conditions.sink=static_cast<std::uint8_t>(SinkKind::Loco);
    for(const auto state:{ControllerState::Unknown,ControllerState::NotWalking,ControllerState::Released,
                          ControllerState::Unreachable,ControllerState::Unobserved}) {
      rig.conditions.controller_state=static_cast<std::uint8_t>(state);
      check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="controller_not_ready",
            "an 802 id alone cannot grant arm capability");
    }
    stationary(rig);
    for(const auto &item:{std::make_pair(std::uint32_t(Paused),std::string("paused")),
                          std::make_pair(std::uint32_t(ManualLatched),std::string("manual_takeover")),
                          std::make_pair(std::uint32_t(RemoteActive),std::string("manual_takeover"))}) {
      rig.conditions.flags=Fusion|Holding|item.first;
      check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]==item.second,
            "stationary mode preserves operator priority: "+item.second);
      const auto status=rig.core.status(rig.feedback,rig.conditions,rig.now);
      check(!status["controller"]["arm_sdk_available"].asBool()&&status["controller"]["scope"]=="stationary",
            "blocked stationary arm capability is reported unavailable");
    }
    stationary(rig);rig.conditions.takeover=true;
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="manual_takeover",
          "independently observed handheld input still refuses stationary engagement");
    rig.conditions.takeover=false;rig.conditions.status_ns=rig.now-3*kS;
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="controller_not_ready"&&
          !rig.core.status(rig.feedback,rig.conditions,rig.now)["controller"]["arm_sdk_available"].asBool(),
          "stale controller status cannot grant stationary arm capability");
    rig.conditions.status_ns=rig.now;rig.feedback.stamp_ns=rig.now-200*kMs;
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]=="joint_state_unavailable"&&
          !rig.core.status(rig.feedback,rig.conditions,rig.now)["controller"]["arm_sdk_available"].asBool(),
          "stationary engagement and availability still require fresh joint feedback");
  }
  {  // ---- stationary motion yields on pause/takeover and never resumes itself ---
    for(const auto &item:{std::make_pair(std::uint32_t(Paused),std::string("paused")),
                          std::make_pair(std::uint32_t(ManualLatched),std::string("manual_takeover")),
                          std::make_pair(std::uint32_t(RemoteActive),std::string("manual_takeover"))}) {
      Rig rig(model);stationary(rig);
      check(rig.engage(),"stationary engaged");
      check(rig.move(rig.request("stationary-stop",0.04,2.0))["accepted"].asBool(),"stationary move started");
      rig.seconds(0.3);rig.conditions.flags|=item.first;rig.tick();
      check(rig.core.query("stationary-stop")["status"]=="interrupted"&&
            rig.core.query("stationary-stop")["reason"]==item.second&&
            rig.core.state()==ArmOutletCore::State::Releasing&&rig.last.weight<1.0,
            "stationary motion immediately hands control back: "+item.second);
      rig.seconds(0.6);
      check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["error"]==item.second,
            "stationary re-engagement is still blocked by the operator priority");
      rig.conditions.flags=Fusion|Holding;
      const Config stopped=rig.core.command();rig.seconds(0.3);
      check(rig.core.command()==stopped&&rig.core.state()==ArmOutletCore::State::Released&&
            rig.core.query("stationary-stop")["status"]=="interrupted",
            "clearing the operator block never restarts the interrupted stationary trajectory");
      check(rig.engage()&&rig.move(rig.request("new-stationary",0.01,1.0))["accepted"].asBool(),
            "only a fresh qualified engage and new move follow the cleared operator gate");
    }
  }
  {  // ---- stationary capability still ends on mode changes and lost feedback ---
    Rig changed(model);stationary(changed);check(changed.engage(),"stationary engaged");
    changed.conditions.controller_state=static_cast<std::uint8_t>(ControllerState::NotWalking);
    changed.tick();
    check(changed.core.state()==ArmOutletCore::State::Releasing&&changed.core.fault()=="controller_not_ready",
          "leaving the verified stationary mode hands the arms back on the next tick");
    Rig lost(model);stationary(lost);check(lost.engage(),"stationary engaged");
    lost.status_alive=false;lost.seconds(model.control().status_stale_s+0.1);
    check(lost.core.state()==ArmOutletCore::State::Releasing&&lost.core.fault()=="controller_status_lost",
          "stationary mode preserves controller status loss release");
    Rig blind(model);stationary(blind);check(blind.engage(),"stationary engaged");
    blind.feedback_alive=false;blind.seconds(0.14);
    check(blind.core.state()==ArmOutletCore::State::Releasing&&blind.core.fault()=="native_reference_unsynchronized",
          "stationary mode releases as soon as joint and native samples lose synchronization");
  }
  {  // ---- native PD preserves the complete original law, not just native tau ---
    Rig rig(model);stationary(rig);
    const Config anchor=rig.feedback.q;
    for(int i=0;i<kJoints;++i) {
      rig.feedback.native.kp[i]=18.0;rig.feedback.native.kd[i]=0.8;
      rig.feedback.native.q[i]=anchor[i]+0.03;rig.feedback.native.dq[i]=0.12;
      rig.feedback.native.tau[i]=0.1;rig.feedback.dq[i]=0.01;
      rig.feedback.tau_est[i]=0.1+18*0.03+0.8*(0.12-0.01);
    }
    check(rig.engage()&&rig.core.nativePdActive()&&rig.last.native_pd,"qualified native PD is active");
    for(int i=0;i<kJoints;++i) {
      check(rig.last.q[i]==anchor[i]&&rig.last.kp[i]==18&&rig.last.kd[i]==0.8,
            "the command begins at measured q and copies native gains without clipping");
      check(std::abs(rig.last.tau[i]-0.736)<1e-12,"feedforward includes native position and velocity-target torque");
    }
    // Change only the observation, not the frozen law; torque remains equivalent
    // for different measured positions and velocities at the same anchor command.
    const Config frozen_kp=rig.last.kp,frozen_kd=rig.last.kd,frozen_tau=rig.last.tau;
    for(int sample=0;sample<7;++sample) {
      Config measured{},velocity{};
      for(int i=0;i<kJoints;++i) {
        measured[i]=anchor[i]+0.002*(sample-3);velocity[i]=0.01*(sample-3);
        rig.feedback.q[i]=measured[i];rig.feedback.dq[i]=velocity[i];
        rig.feedback.tau_est[i]=rig.feedback.native.tau[i]+18*(rig.feedback.native.q[i]-measured[i])+
          0.8*(rig.feedback.native.dq[i]-velocity[i]);
      }
      rig.tick();
      check(rig.core.state()==ArmOutletCore::State::Holding,"qualified native PD remains held");
      for(int i=0;i<kJoints;++i) {
        const double output=rig.last.tau[i]+rig.last.kp[i]*(rig.last.q[i]-measured[i])-rig.last.kd[i]*velocity[i];
        check(std::abs(output-rig.feedback.tau_est[i])<1e-12,"reparameterized output equals the native law");
      }
    }
    rig.core.release("alice","test",true,rig.wall);rig.tick();
    check(rig.last.native_pd&&rig.last.kp==frozen_kp&&rig.last.kd==frozen_kd&&rig.last.tau==frozen_tau,
          "release retains frozen native gains and holding torque");
    rig.seconds(1.5);
    check(!rig.core.nativePdActive()&&!rig.last.publish,"native policy clears only after release and its tail");
    Rig walking(model);check(walking.engage()&&!walking.last.native_pd,"Walking needs no native/body data");
    for(int i=0;i<kJoints;++i)
      check(walking.last.kp[i]==model.control().kp[i]&&walking.last.kd[i]==model.control().kd[i]&&walking.last.tau[i]==0,
            "Walking output keeps its original gains and zero feedforward");
  }
  {  // ---- absent, unstable, invalid and over-budget references never engage ----
    const auto rejects=[&](const std::function<void(Rig&)> &change,const std::string &reason) {
      Rig rig(model);stationary(rig);change(rig);
      const auto reply=rig.core.engage(rig.feedback,rig.conditions,rig.now);
      check(!reply["accepted"].asBool()&&reply["error"]==reason,"native qualification rejects "+reason);
      check(!rig.core.holdsArms()&&!rig.core.nativePdActive(),"failed qualification never takes the arms");
      check(!rig.core.status(rig.feedback,rig.conditions,rig.now)["controller"]["arm_sdk_available"].asBool(),
            "failed native qualification is unavailable in status");
    };
    rejects([](Rig&r){r.feedback.native.seen=false;},"native_reference_unavailable");
    rejects([](Rig&r){r.feedback.native.valid=false;},"native_reference_invalid");
    rejects([](Rig&r){r.feedback.body_seen=false;},"body_state_unavailable");
    rejects([](Rig&r){r.feedback.native.stamp_ns=r.now-101*kMs;},"native_reference_stale");
    rejects([](Rig&r){r.feedback.native.stamp_ns=r.now+1;},"native_reference_stale");
    rejects([](Rig&r){r.feedback.native.stamp_ns=r.now-5*kMs-1;},"native_reference_unsynchronized");
    rejects([](Rig&r){r.feedback.native.stable_for_ns=25*kS-1;},"native_reference_unstable");
    rejects([](Rig&r){r.feedback.native.stable_for_ns=0;},"native_reference_unstable");
    rejects([](Rig&r){r.feedback.native.kp[3]=0;},"native_gains_invalid");
    rejects([](Rig&r){r.feedback.native.kp[3]=-1;},"native_gains_invalid");
    rejects([&](Rig&r){r.feedback.native.kp[8]=model.control().kp[8]+0.001;},"native_gains_invalid");
    rejects([](Rig&r){r.feedback.native.kd[0]=3.001;},"native_gains_invalid");
    rejects([&](Rig&r){r.feedback.native.kd[3]=model.control().kd[3]+0.001;},"native_gains_invalid");
    rejects([](Rig&r){r.feedback.native.kp[3]=std::nan("");},"native_gains_invalid");
    rejects([](Rig&r){r.feedback.tau_est[3]=std::nan("");},"native_reference_invalid");
    rejects([](Rig&r){r.feedback.tau_est[3]+=0.50001;},"native_torque_mismatch");
    rejects([](Rig&r){r.feedback.dq[3]=0.15001;},"joint_velocity_not_stationary");
    rejects([](Rig&r){r.feedback.leg_dq[2]=0.15001;},"body_leg_velocity");
    rejects([](Rig&r){r.feedback.imu_gyro[1]=0.35001;},"body_angular_velocity");
    rejects([](Rig&r){r.feedback.imu_rpy[0]=std::nan("");},"body_state_invalid");
    rejects([](Rig&r){r.feedback.imu_rpy[1]=0.30001;},"body_attitude_invalid");
    for(const int joint:{0,3,7,8,9,14,15,16})
      rejects([&](Rig&r){r.feedback.native.q[joint]=r.feedback.q[joint];r.feedback.native.dq[joint]=0;
        r.feedback.native.tau[joint]=((joint>=7&&joint<=9)||joint>=14?3.0:5.0)+0.001;},"native_feedforward_limit");
    rejects([](Rig&r){const int i=7;r.feedback.native.q[i]=r.feedback.q[i];r.feedback.native.dq[i]=0;
      r.feedback.native.tau[i]=2.9;r.feedback.native.kd[i]=1;r.feedback.dq[i]=-0.14;},"native_total_torque_limit");
    Rig allowed(model);stationary(allowed);allowed.feedback.native.kd[0]=3.0;
    allowed.feedback.tau_est[0]=0.05+5*0.01+3*0.02;
    check(allowed.engage(),"waist native damping up to three remains qualified");
  }
  {  // ---- the engage anchor cannot drift through repeated small trajectories --
    Rig rig(model);stationary(rig);check(rig.engage(),"native PD engaged");
    check(rig.move(rig.request("anchor-first",0.04,1.0))["accepted"].asBool(),"first small native move admitted");
    rig.seconds(2.0);
    const auto reply=rig.move(rig.request("anchor-escape",0.02,1.0));
    check(reply["error"]=="stationary_anchor_limit"&&rig.core.state()==ArmOutletCore::State::Holding,
          "a second small move cannot exceed the original engage anchor");
    check(std::abs(rig.core.command()[6]-0.34)<1e-9,"rejected anchor escape changes no command");
  }
  {  // ---- explicit Integration uses model motion limits, not qualification caps
    Rig qualified(model);stationary(qualified);qualified.feedback.native.stable_for_ns=0;
    check(qualified.core.engage(qualified.feedback,qualified.conditions,qualified.now)["error"]=="native_reference_unstable"&&
          qualified.core.status(qualified.feedback,qualified.conditions,qualified.now)["controller"]["admission_mode"]=="qualified",
          "Qualified remains the default and requires the continuous reference qualification");
    Rig integration(model,ArmAdmissionMode::Integration);stationary(integration);
    integration.feedback.native.stable_for_ns=0;
    check(integration.engage(),"explicit Integration admits a currently safe native reference without waiting 25 seconds");
    const auto kp=integration.last.kp,kd=integration.last.kd,tau=integration.last.tau;
    integration.feedback.native.q[1]+=0.005;integration.feedback.native.dq[1]+=0.02;
    integration.feedback.native.tau[1]+=0.04;integration.feedback.native.kp[1]+=0.00005;
    integration.feedback.native.kd[1]+=0.00005;integration.tick();
    check(integration.core.state()==ArmOutletCore::State::Holding&&integration.last.kp==kp&&
          integration.last.kd==kd&&integration.last.tau==tau,
          "Integration holds with zero stable time and bounded reference noise without adapting its frozen law");
    const auto status=integration.core.status(integration.feedback,integration.conditions,integration.now);
    check(status["controller"]["admission_mode"]=="integration"&&
          status["controller"]["arm_sdk_available"].asBool()&&
          !status["controller"]["motion_validated"].asBool()&&!status["controller"]["walking"].asBool(),
          "Integration reports current SDK availability separately from unvalidated motion and walking");
    check(integration.move(integration.request("integration-range",0.05001,1.0))["accepted"].asBool(),
          "Integration admits a model-safe arm target outside the qualification anchor");
    check(status["anchor_limit_rad"].isNull()&&status["motion_range"]=="model_joint_limits"&&
          status["tracking_limit_rad"].asDouble()==model.control().tracking_error_rad&&
          status["native_source_guard"]=="waist_reference"&&status["torque_guard"]=="sdk_output_and_measured",
          "status distinguishes allowed range, real tracking guard and active torque evidence");
    Rig walking(model,ArmAdmissionMode::Integration);
    check(walking.engage()&&!walking.last.native_pd&&walking.last.tau==Config{},
          "Integration configuration never changes Walking admission or its zero feedforward");
    bool invalid=false;
    try{ArmOutletCore bad(model,static_cast<ArmAdmissionMode>(99));}catch(const std::invalid_argument&){invalid=true;}
    check(invalid,"an invalid admission enum cannot silently disable qualification");
  }
  {  // ---- Integration preserves all native live protection and hand-back paths
    const auto guarded=[&](const std::function<void(Rig&)> &change,const std::string &reason) {
      Rig rig(model,ArmAdmissionMode::Integration);stationary(rig);rig.feedback.native.stable_for_ns=0;
      check(rig.engage(),"Integration native PD engaged");change(rig);rig.tick();
      check(rig.core.state()==ArmOutletCore::State::Releasing&&rig.core.fault()==reason,
            "Integration still fast-releases for "+reason);
    };
    guarded([](Rig&r){r.feedback.native.valid=false;},"native_reference_invalid");
    guarded([](Rig&r){r.native_alive=false;r.feedback.native.stamp_ns=r.now-101*kMs;},"native_reference_stale");
    guarded([](Rig&r){r.conditions.takeover=true;},"manual_takeover");
    guarded([](Rig&r){r.conditions.flags|=ManualLatched;},"manual_takeover");
    guarded([](Rig&r){r.conditions.flags|=Paused;},"paused");
    guarded([&](Rig&r){r.feedback.q[6]-=model.control().tracking_error_rad+0.00001;},"stationary_tracking_error");
    guarded([&](Rig&r){r.feedback.leg_dq[0]=model.control().integration_body_leg_velocity_rad_s+0.00001;},"body_leg_velocity");
    guarded([&](Rig&r){r.feedback.leg_q[0]+=model.control().integration_body_leg_displacement_rad+0.00001;},"body_leg_displacement");
    guarded([&](Rig&r){r.feedback.imu_rpy[0]+=model.control().integration_body_roll_pitch_change_rad+0.00001;},"body_attitude_changed");
    guarded([&](Rig&r){r.feedback.tau_est[8]=model.control().torque_limit[8]+0.001;},"measured_torque_limit");
    guarded([](Rig&r){r.feedback.native.kp[3]=0;},"native_gains_invalid");
    const auto &reference_limits=model.control().integration_reference_limits;
    guarded([&](Rig&r){r.feedback.native.q[1]+=reference_limits.q_rad+0.00001;},"native_reference_changed");
    guarded([&](Rig&r){r.feedback.native.dq[1]+=reference_limits.dq_rad_s+0.00001;},"native_reference_changed");
    guarded([&](Rig&r){r.feedback.native.tau[1]+=reference_limits.tau_nm+0.00001;},"native_reference_changed");
    guarded([&](Rig&r){r.feedback.native.kp[1]+=reference_limits.kp+0.00001;},"native_reference_changed");
    guarded([&](Rig&r){r.feedback.native.kd[1]+=reference_limits.kd+0.00001;},"native_reference_changed");
    guarded([](Rig&r){r.conditions.fsm_id=803;},"stationary_mode_changed");
    Rig unsynchronized(model,ArmAdmissionMode::Integration);stationary(unsynchronized);
    unsynchronized.feedback.native.stable_for_ns=0;unsynchronized.feedback.native.stamp_ns-=5*kMs+1;
    check(unsynchronized.core.engage(unsynchronized.feedback,unsynchronized.conditions,unsynchronized.now)["error"]==
          "native_reference_unsynchronized","Integration still rejects unsynchronized samples before engagement");
    Rig tilted(model,ArmAdmissionMode::Integration);stationary(tilted);tilted.feedback.native.stable_for_ns=0;
    tilted.feedback.imu_rpy[0]=model.control().integration_body_roll_pitch_absolute_rad+0.00001;
    check(tilted.core.engage(tilted.feedback,tilted.conditions,tilted.now)["error"]=="body_attitude_invalid",
          "Integration still rejects an unsafe initial tilt");
    Rig torque(model,ArmAdmissionMode::Integration);stationary(torque);torque.feedback.native.stable_for_ns=0;
    torque.feedback.native.q[8]=torque.feedback.q[8];torque.feedback.native.dq[8]=0;
    torque.feedback.native.tau[8]=model.control().torque_limit[8]-0.05;torque.feedback.native.kd[8]=1;torque.feedback.dq[8]=-0.14;
    check(torque.core.engage(torque.feedback,torque.conditions,torque.now)["error"]=="native_total_torque_limit",
          "Integration preserves the full PD torque budget, beyond its feedforward-only budget");
  }
  {  // ---- only Integration source-reference drift uses the model's tolerances
    const auto &limits=model.control().integration_reference_limits;
    check(limits.q_rad==0.35&&limits.dq_rad_s==1.0&&limits.tau_nm==10.0&&limits.kp==20.0&&limits.kd==2.0,
          "the production model explicitly configures all five enlarged reference tolerances");
    struct Change {const char *field;Config NativeArmReference::*values;double limit;};
    const std::array<Change,5> changes{{{"q",&NativeArmReference::q,limits.q_rad},
      {"dq",&NativeArmReference::dq,limits.dq_rad_s},{"tau",&NativeArmReference::tau,limits.tau_nm},
      {"kp",&NativeArmReference::kp,limits.kp},{"kd",&NativeArmReference::kd,limits.kd}}};
    for(const auto &change:changes)for(const double direction:{-1.0,1.0}) {
      Rig rig(model,ArmAdmissionMode::Integration);stationary(rig);
      auto &reference=rig.feedback.native;
      reference.q[0]=reference.dq[0]=reference.tau[0]=rig.feedback.tau_est[0]=0;
      reference.kp[0]=direction>0?20.0:40.0;reference.kd[0]=direction>0?0.5:2.5;
      reference.stable_for_ns=0;
      const double baseline=(reference.*change.values)[0];
      const auto before=rig.core.status(rig.feedback,rig.conditions,rig.now);
      check(before["source_reference_change_limits"]["q_rad"]==limits.q_rad&&
            before["source_reference_change_limits"]["dq_rad_s"]==limits.dq_rad_s&&
            before["source_reference_change_limits"]["tau_nm"]==limits.tau_nm&&
            before["source_reference_change_limits"]["kp"]==limits.kp&&
            before["source_reference_change_limits"]["kd"]==limits.kd,
            "effective Integration reference tolerances are observable before engaging");
      check(rig.engage(),"Integration engages before a bounded "+std::string(change.field)+" reference change");
      const auto kp=rig.last.kp,kd=rig.last.kd,tau=rig.last.tau;
      (reference.*change.values)[0]=baseline+direction*change.limit;rig.tick();
      check(rig.core.state()==ArmOutletCore::State::Holding&&rig.last.kp==kp&&rig.last.kd==kd&&rig.last.tau==tau,
            "either signed reference change exactly at its limit is allowed without retuning the SDK law");
      const double changed=baseline+direction*(change.limit+0.00001);
      (reference.*change.values)[0]=changed;
      const auto observed=rig.core.status(rig.feedback,rig.conditions,rig.now);
      check(observed["hold"]=="native_reference_changed"&&!observed.isMember("fault")&&
            !observed.isMember("source_reference_change_detail")&&!observed.isMember("fault_detail"),
            "reading status detects but does not persist or execute a reference-change fault");
      rig.tick();
      const auto failed=rig.core.status(rig.feedback,rig.conditions,rig.now);
      const auto detail=failed["source_reference_change_detail"];
      check(rig.core.state()==ArmOutletCore::State::Releasing&&failed["fault"]=="native_reference_changed"&&
            detail["code"]=="native_reference_changed"&&detail["joint"]==model.jointName(0)&&
            detail["field"]==change.field&&detail["baseline"].asDouble()==baseline&&
            detail["current"].asDouble()==changed&&std::abs(detail["delta"].asDouble()-change.limit-0.00001)<1e-12&&
            detail["limit"].asDouble()==change.limit&&failed["fault_detail"]==detail,
            "a reference change just beyond its limit reports the actual joint, field and values");
      (reference.*change.values)[0]=baseline;
      reference.tau[1]+=limits.tau_nm+0.1;
      check(rig.core.status(rig.feedback,rig.conditions,rig.now)["source_reference_change_detail"]==detail,
            "later source samples do not replace the first hand-back cause");
      rig.core.faultRelease("publisher_write_failed",rig.wall);
      const auto overwritten=rig.core.status(rig.feedback,rig.conditions,rig.now);
      check(overwritten["fault"]=="publisher_write_failed"&&!overwritten.isMember("fault_detail")&&
            overwritten["source_reference_change_detail"]==detail,
            "a later fault cannot mislabel the original source-reference evidence as its own detail");
      rig.seconds(1.0);stationary(rig);rig.feedback.native.stable_for_ns=0;
      check(rig.engage()&&!rig.core.status(rig.feedback,rig.conditions,rig.now).isMember("source_reference_change_detail"),
            "a newly accepted engagement clears the old session's reference-change detail");
    }
    for(const bool damping:{false,true}) {
      Rig rig(model,ArmAdmissionMode::Integration);stationary(rig);
      auto &reference=rig.feedback.native;
      reference.q[0]=reference.dq[0]=reference.tau[0]=rig.feedback.tau_est[0]=0;
      reference.kp[0]=50;reference.kd[0]=2.5;
      check(rig.engage(),"a currently bounded source gain engages");
      if(damping)reference.kd[0]+=1.0;else reference.kp[0]+=15.0;
      rig.tick();
      check(rig.core.state()==ArmOutletCore::State::Releasing&&rig.core.fault()=="native_gains_invalid"&&
            !rig.core.status(rig.feedback,rig.conditions,rig.now).isMember("source_reference_change_detail"),
            "enlarged drift tolerances never override the independent absolute source-gain bound");
    }
    Rig qualified(model);stationary(qualified);
    const auto qualified_limits=qualified.core.status(qualified.feedback,qualified.conditions,qualified.now)["source_reference_change_limits"];
    check(qualified_limits["q_rad"]==0.01&&qualified_limits["dq_rad_s"]==0.05&&
          qualified_limits["tau_nm"]==0.1&&qualified_limits["kp"]==0.0001&&qualified_limits["kd"]==0.0001,
          "Qualified always reports its original thresholds despite enlarged Integration configuration");
    check(qualified.engage(),"Qualified engages with the same model");
    qualified.feedback.native.q[3]+=0.01001;qualified.tick();
    check(qualified.core.fault()=="native_reference_changed"&&
          qualified.core.status(qualified.feedback,qualified.conditions,qualified.now)["fault_detail"]["joint"]==model.jointName(3),
          "Qualified still guards all seventeen source joints with its original limits");
  }
  {  // ---- Integration IMU limits remain distinct from Qualified and use radians
    check(model.control().integration_body_roll_pitch_absolute_rad==0.60&&
          model.control().integration_body_roll_pitch_change_rad==0.25&&
          model.control().integration_body_gyro_norm_rad_s==1.05,
          "the official model contains the three individually requested IMU limits");
    for(const auto mode:{ArmAdmissionMode::Integration,ArmAdmissionMode::Qualified}) {
      const bool qualified=mode==ArmAdmissionMode::Qualified;
      const double absolute=qualified?0.3:model.control().integration_body_roll_pitch_absolute_rad;
      const double change=qualified?0.05:model.control().integration_body_roll_pitch_change_rad;
      const double gyro=qualified?0.35:model.control().integration_body_gyro_norm_rad_s;
      for(int axis=0;axis<2;++axis)for(const double sign:{-1.0,1.0}) {
        Rig tilted(model,mode);stationary(tilted);tilted.feedback.imu_rpy[axis]=sign*absolute;
        check(tilted.core.engage(tilted.feedback,tilted.conditions,tilted.now)["accepted"].asBool(),
              "either signed absolute roll/pitch boundary admits handover");
        tilted.tick();check(tilted.core.state()==ArmOutletCore::State::Engaging,
                           "unchanged absolute-boundary attitude stays within its frozen anchor");
        tilted.feedback.imu_rpy[axis]=sign*(absolute+0.00001);tilted.tick();
        const auto absolute_snapshot=tilted.core.faultSnapshot();
        check(tilted.core.fault()=="body_attitude_invalid"&&
              absolute_snapshot["trigger"]["axis_index"]==axis&&
              absolute_snapshot["trigger"]["actual"].asDouble()==sign*(absolute+0.00001)&&
              absolute_snapshot["trigger"]["limit"].asDouble()==absolute,
              "absolute attitude overflow records its actual axis, signed value and mode limit");
        Rig changed(model,mode);stationary(changed);check(changed.engage(),"relative-attitude session engages");
        for(const double fraction:{0.4,0.8,1.0}) {
          changed.feedback.imu_rpy[axis]=sign*change*fraction;changed.tick();
          check(changed.core.state()==ArmOutletCore::State::Holding,
                "attitude within the original anchor limit remains held");
        }
        changed.feedback.imu_rpy[axis]=sign*(change+0.00001);changed.tick();
        const auto delta_snapshot=changed.core.faultSnapshot();
        check(changed.core.fault()=="body_attitude_changed"&&
              delta_snapshot["trigger"]["field"]=="imu_rpy_delta"&&
              delta_snapshot["trigger"]["axis_index"]==axis&&
              delta_snapshot["trigger"]["anchor"].asDouble()==0.0&&
              delta_snapshot["trigger"]["delta"].asDouble()>change&&
              delta_snapshot["trigger"]["limit"].asDouble()==change,
              "cumulative attitude drift uses the initial anchor, not the preceding sample");
      }
      for(const double sign:{-1.0,1.0}) {
        Rig spinning(model,mode);stationary(spinning);spinning.feedback.imu_gyro[2]=sign*gyro;
        check(spinning.core.engage(spinning.feedback,spinning.conditions,spinning.now)["accepted"].asBool(),
              "either signed angular-speed norm boundary admits handover");
        spinning.tick();check(spinning.core.state()==ArmOutletCore::State::Engaging,"norm boundary stays valid");
        spinning.feedback.imu_gyro[2]=sign*(gyro+0.00001);spinning.tick();
        const auto snapshot=spinning.core.faultSnapshot();
        check(spinning.core.fault()=="body_angular_velocity"&&snapshot["trigger"]["field"]=="imu_gyro_norm"&&
              snapshot["trigger"]["norm"].asDouble()>gyro&&snapshot["trigger"]["limit"].asDouble()==gyro,
              "angular-speed overflow records the Euclidean norm and effective limit");
      }
      Rig combined(model,mode);stationary(combined);check(combined.engage(),"combined gyro session engages");
      combined.feedback.imu_gyro[0]=0.8*gyro;combined.feedback.imu_gyro[1]=0.8*gyro;combined.tick();
      check(combined.core.fault()=="body_angular_velocity",
            "combined angular velocity is rejected even when each component is under the norm limit");
      for(const bool invalid_gyro:{false,true}) {
        Rig invalid(model,mode);stationary(invalid);
        if(invalid_gyro)invalid.feedback.imu_gyro[1]=std::numeric_limits<double>::infinity();
        else invalid.feedback.imu_rpy[2]=std::nan("");
        check(invalid.core.engage(invalid.feedback,invalid.conditions,invalid.now)["error"]=="body_state_invalid",
              "non-finite IMU feedback is rejected independently of configured limits");
      }
      const auto limits=combined.core.status(combined.feedback,combined.conditions,combined.now)["protection_limits"];
      check(limits["body_roll_pitch_absolute_rad"].asDouble()==absolute&&
            limits["body_roll_pitch_change_rad"].asDouble()==change&&limits["body_gyro_norm_rad_s"].asDouble()==gyro,
            "reported IMU thresholds match the current admission mode");
    }
    auto wrap_data=model_data;wrap_data["control"]["integration_body_roll_pitch_absolute_rad"]=7.0;
    const Model wrap_model(wrap_data,"rubber_hand");Rig wrap(wrap_model,ArmAdmissionMode::Integration);stationary(wrap);
    constexpr double pi=3.14159265358979323846;
    wrap.feedback.imu_rpy[0]=pi-0.05;check(wrap.engage(),"synthetic wrapped-angle session engages");
    wrap.feedback.imu_rpy[0]=-pi+0.05;wrap.tick();
    check(wrap.core.state()==ArmOutletCore::State::Holding,"relative attitude uses the shortest angle across pi");
    wrap.feedback.imu_rpy[0]=-pi+0.25;wrap.tick();
    check(wrap.core.fault()=="body_attitude_changed","wrapped drift remains relative to the fixed engagement anchor");
  }
  {  // ---- only Integration's two leg-feedback gates use their configured limits
    check(model.control().integration_body_leg_velocity_rad_s==0.75&&
          model.control().integration_body_leg_displacement_rad==0.40,
          "the official model scales exactly the two requested Integration leg gates by five");
    for(const auto mode:{ArmAdmissionMode::Integration,ArmAdmissionMode::Qualified}) {
      const bool qualified=mode==ArmAdmissionMode::Qualified;
      const double velocity=qualified?0.15:model.control().integration_body_leg_velocity_rad_s;
      const double displacement=qualified?0.08:model.control().integration_body_leg_displacement_rad;
      for(const double sign:{-1.0,1.0}) {
        Rig speed(model,mode);stationary(speed);speed.feedback.leg_dq[2]=sign*velocity;
        check(speed.core.engage(speed.feedback,speed.conditions,speed.now)["accepted"].asBool(),
              "either signed leg velocity exactly at its mode's limit may engage");
        speed.tick();
        check(speed.core.state()==ArmOutletCore::State::Engaging&&speed.core.fault().empty(),
              "a boundary leg velocity does not interrupt weight blending");
        const auto limits=speed.core.status(speed.feedback,speed.conditions,speed.now)["protection_limits"];
        check(limits["body_leg_velocity_rad_s"].asDouble()==velocity&&
              limits["body_leg_displacement_rad"].asDouble()==displacement,
              "mode-specific leg limits are the same values used by live guards");
        speed.feedback.leg_dq[2]=sign*(velocity+0.00001);speed.tick();
        const auto speed_snapshot=speed.core.faultSnapshot();
        check(speed.core.state()==ArmOutletCore::State::Releasing&&speed.core.fault()=="body_leg_velocity"&&
              speed_snapshot["trigger"]["motor_index"]==2&&
              speed_snapshot["trigger"]["actual"].asDouble()==sign*(velocity+0.00001)&&
              speed_snapshot["trigger"]["limit"].asDouble()==velocity,
              "either signed velocity just above the limit releases and records the same effective limit");
        Rig position(model,mode);stationary(position);check(position.engage(),"leg-displacement session engages");
        position.feedback.leg_q[4]=sign*displacement;position.tick();
        check(position.core.state()==ArmOutletCore::State::Holding&&position.core.fault().empty(),
              "either signed leg displacement exactly at its mode's limit is allowed");
        position.feedback.leg_q[4]=sign*(displacement+0.00001);position.tick();
        const auto position_snapshot=position.core.faultSnapshot();
        check(position.core.state()==ArmOutletCore::State::Releasing&&
              position.core.fault()=="body_leg_displacement"&&
              position_snapshot["trigger"]["field"]=="leg_q_delta"&&
              position_snapshot["trigger"]["motor_index"]==4&&position_snapshot["trigger"]["anchor"].asDouble()==0.0&&
              position_snapshot["trigger"]["actual"].asDouble()==sign*(displacement+0.00001)&&
              position_snapshot["trigger"]["delta"].asDouble()==displacement+0.00001&&
              position_snapshot["trigger"]["limit"].asDouble()==displacement,
              "either signed displacement just above the limit releases with raw value, anchor and delta");
      }
      for(const bool bad_speed:{false,true}) {
        Rig invalid(model,mode);stationary(invalid);
        if(bad_speed)invalid.feedback.leg_dq[0]=std::numeric_limits<double>::infinity();
        else invalid.feedback.leg_q[0]=std::nan("");
        check(invalid.core.engage(invalid.feedback,invalid.conditions,invalid.now)["error"]=="body_state_invalid",
              "enlarged numeric leg limits never admit non-finite leg feedback");
      }
    }
    Rig independent(model,ArmAdmissionMode::Integration);stationary(independent);
    independent.feedback.leg_dq[0]=0.75;independent.feedback.dq[3]=0.15001;
    check(independent.core.engage(independent.feedback,independent.conditions,independent.now)["error"]==
          "joint_velocity_not_stationary","the arm's original engagement stationarity limit is unchanged");
    independent.feedback.dq[3]=0;check(independent.engage(),"Integration can engage with a boundary leg speed");
    independent.feedback.imu_rpy[0]=model.control().integration_body_roll_pitch_change_rad+0.00001;independent.tick();
    check(independent.core.fault()=="body_attitude_changed",
          "the independent IMU displacement guard still applies at the enlarged leg-speed boundary");
  }
  {  // ---- first native exit diagnostics do not depend on a later hold reason
    Rig rig(planned_only_model,ArmAdmissionMode::Integration);stationary(rig);
    rig.feedback.native.stable_for_ns=0;
    const auto idle=rig.core.status(rig.feedback,rig.conditions,rig.now);
    const auto limits=idle["protection_limits"];
    const double leg_velocity=model.control().integration_body_leg_velocity_rad_s;
    const double leg_displacement=model.control().integration_body_leg_displacement_rad;
    const double observed_leg_dq=-(leg_velocity+0.01);
    check(limits["scope"]=="stationary_native_pd"&&
          limits["body_leg_velocity_rad_s"].asDouble()==leg_velocity&&
          limits["body_leg_displacement_rad"].asDouble()==leg_displacement&&
          limits["body_roll_pitch_absolute_rad"].asDouble()==model.control().integration_body_roll_pitch_absolute_rad&&
          limits["body_roll_pitch_change_rad"].asDouble()==model.control().integration_body_roll_pitch_change_rad&&
          limits["body_gyro_norm_rad_s"].asDouble()==model.control().integration_body_gyro_norm_rad_s&&
          limits["body_guard_duration_s"]==0.0,
          "effective body limits expose their instantaneous engineering thresholds before engagement");
    check(limits["engage_joint_velocity_rad_s"]==0.15&&
          limits["active_joint_velocity_rad_s"].asDouble()==model.limits().max_joint_speed&&
          limits["native_tracking_error_rad"].asDouble()==model.control().tracking_error_rad&&
          limits["native_feedback_fresh_s"]==0.1&&limits["native_pair_skew_s"]==0.005&&
          limits["native_torque_mismatch_nm"]==0.5&&!idle.isMember("fault_snapshot"),
          "native limits and the absence of an exit snapshot are observable without writing");
    check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),"native engagement begins");
    rig.tick();const double weight=rig.last.weight;
    rig.feedback.leg_dq[3]=leg_velocity;rig.feedback.leg_dq[7]=observed_leg_dq;
    const auto observed=rig.core.status(rig.feedback,rig.conditions,rig.now);
    check(observed["hold"]=="body_leg_velocity"&&!observed.isMember("fault_snapshot")&&
          rig.core.faultSnapshot().isNull(),"status detection never creates a fault snapshot");
    rig.tick();
    const auto snapshot=rig.core.faultSnapshot();
    check(snapshot["reason"]=="body_leg_velocity"&&snapshot["phase"]=="engaging"&&
          snapshot["weight"].asDouble()==weight&&snapshot["now_ns"].asInt64()==rig.now&&
          rig.core.state()==ArmOutletCore::State::Releasing,
          "a real exit freezes its phase, weight and time before reducing ownership");
    check(snapshot["q"].size()==17&&snapshot["dq"].size()==17&&snapshot["tau_est"].size()==17&&
          snapshot["leg_q"].size()==12&&snapshot["leg_dq"].size()==12&&
          snapshot["imu_rpy"].size()==3&&snapshot["imu_gyro"].size()==3&&snapshot["anchor"].size()==17,
          "the first snapshot retains every reported joint and body input");
    check(snapshot["leg_dq"][7].asDouble()==observed_leg_dq&&snapshot["trigger"]["field"]=="leg_dq"&&
          snapshot["trigger"]["motor_index"]==7&&snapshot["trigger"]["actual"].asDouble()==observed_leg_dq&&
          snapshot["trigger"]["absolute_actual"].asDouble()==std::abs(observed_leg_dq)&&
          snapshot["trigger"]["limit"].asDouble()==leg_velocity&&
          snapshot["protection_limits"]==limits,
          "leg speed diagnosis identifies the triggering raw feedback index and effective limit");
    rig.feedback.leg_dq.fill(0);rig.feedback.dq[3]=model.limits().max_joint_speed+0.01;
    check(rig.core.status(rig.feedback,rig.conditions,rig.now)["hold"]=="joint_velocity_limit"&&
          rig.core.faultSnapshot()==snapshot,"a later different hold reason cannot overwrite the first exit");
    rig.feedback.dq.fill(0);
    check(rig.core.status(rig.feedback,rig.conditions,rig.now)["hold"]=="none"&&
          rig.core.faultSnapshot()==snapshot,"cleared live feedback does not erase the historical cause");
    rig.core.faultRelease("later_publication_failure",rig.wall);
    check(rig.core.fault()=="later_publication_failure"&&rig.core.faultSnapshot()==snapshot,
          "a later adapter fault cannot replace the first native guard snapshot");
    rig.seconds(1.0);
    check(rig.core.state()==ArmOutletCore::State::Released&&
          rig.core.status(rig.feedback,rig.conditions,rig.now)["fault_snapshot"]==snapshot,
          "the released service still exposes its first exit evidence");
    check(rig.engage()&&rig.core.faultSnapshot().isNull()&&
          !rig.core.status(rig.feedback,rig.conditions,rig.now).isMember("fault_snapshot"),
          "a newly accepted engagement clears the prior session snapshot");
    for(const bool manual:{false,true}) {
      Rig guarded(planned_only_model,ArmAdmissionMode::Integration);stationary(guarded);
      check(guarded.engage(),"native session begins for an independent guard");
      if(manual)guarded.conditions.takeover=true;
      else {guarded.feedback_alive=false;guarded.feedback.stamp_ns=guarded.now-101*kMs;}
      guarded.tick();const std::string reason=manual?"manual_takeover":"joint_state_stale";
      check(guarded.core.state()==ArmOutletCore::State::Releasing&&guarded.core.fault()==reason&&
            guarded.core.faultSnapshot()["reason"]==reason,
            "diagnostics preserve the existing "+reason+" handback protection");
    }
    Rig qualified(model);stationary(qualified);
    const auto qualified_limits=qualified.core.status(qualified.feedback,qualified.conditions,qualified.now)["protection_limits"];
    check(qualified_limits["active_joint_velocity_rad_s"]==0.15&&
          qualified_limits["native_tracking_error_rad"]==0.05&&qualified_limits["anchor_limit_rad"]==0.05&&
          qualified_limits["requires_qualified_stability"].asBool(),
          "diagnostics report Qualified limits without changing their behavior");
  }
  {  // ---- actual Integration paths are checked independently of planned paths
    const Model &model=monitored_model;
    for(const std::string phase:{"engaging","holding","moving","releasing"}) {
      Rig rig(model,ArmAdmissionMode::Integration);stationary(rig);
      rig.feedback.native.stable_for_ns=0;
      if(phase=="engaging")
        check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),"Integration begins engaging");
      else check(rig.engage(),"Integration engaged for measured clearance "+phase);
      if(phase=="moving")
        check(rig.move(rig.request("measured-collision",0.02,1.0))["accepted"].asBool(),
              "the commanded path is collision-free before measured deviation");
      if(phase=="releasing")
        check(rig.core.release("alice","test",false,rig.wall)["accepted"].asBool(),"ordinary release begins");
      const auto policy=rig.core.status(rig.feedback,rig.conditions,rig.now);
      check(policy["measured_collision_check_enabled"].asBool()&&policy["collision_policy"]=="runtime_checked"&&
            policy["controller"]["measured_collision_check_enabled"].asBool(),
            "explicitly monitored Integration reports its runtime clearance policy");
      rig.follow=false;rig.feedback.q[4]=-0.1;
      check(std::abs(rig.feedback.q[4]-rig.core.command()[4])<model.control().tracking_error_rad,
            "measured torso entry remains inside the permitted tracking error");
      const double before=rig.last.weight;
      rig.tick();
      check(rig.core.state()==ArmOutletCore::State::Releasing&&
            rig.core.fault()=="measured_path_through_body:left:torso",
            "actual torso entry fast-releases during "+phase);
      if(phase=="moving")
        check(rig.core.query("measured-collision")["status"]=="interrupted",
              "measured collision cannot finish an otherwise safe planned move");
      if(phase=="releasing")
        check(before-rig.last.weight>=0.02/model.control().fast_release_s-1e-9,
              "measured collision shortens an ordinary release to the fault ramp");
    }
  }
  {  // ---- per-arm measured history cannot reset or hide behind the other arm
    const Model &model=monitored_model;
    const auto gap=[](const std::vector<std::pair<std::string,double>> &gaps,const std::string &volume) {
      for(const auto &item:gaps)if(item.first==volume)return item.second;
      throw std::runtime_error("missing clearance volume "+volume);
    };
    for(const int side:{0,1})for(const bool escapes:{false,true}) {
      Rig rig(model,ArmAdmissionMode::Integration);
      const int joint=side==0?4:11,other=side==0?11:4;
      const double sign=side==0?-1.0:1.0;
      rig.feedback.q[joint]=sign*0.12;rig.feedback.q[other]=-sign*0.15;
      stationary(rig);rig.feedback.native.stable_for_ns=0;
      const double aggregate=gap(model.clearances(rig.feedback.q),"torso");
      const double initial=gap(model.clearances(rig.feedback.q,side),"torso");
      check(aggregate<initial&&initial<0,"the other arm starts deeper in the torso envelope");
      check(rig.engage(),"an existing envelope overlap can be held at engagement");
      rig.tick(100);
      check(rig.core.state()==ArmOutletCore::State::Holding,
            "an unchanged initial overlap never trips the measured history");
      rig.follow=false;rig.feedback.q[joint]=sign*(escapes?0.08:0.10);rig.tick();
      check(rig.core.state()==ArmOutletCore::State::Holding,
            "the measured arm may monotonically leave an initial overlap");
      check(std::abs(gap(model.clearances(rig.feedback.q),"torso")-aggregate)<1e-12,
            "the other arm masks this improvement in aggregated clearances");
      rig.feedback.q[joint]=sign*(escapes?0.10:0.115);
      check(std::abs(gap(model.clearances(rig.feedback.q),"torso")-aggregate)<1e-12&&
            gap(model.clearances(rig.feedback.q,side),"torso")>initial,
            "regression is hidden by aggregation and remains shallower than the engagement overlap");
      rig.tick();
      check(rig.core.state()==ArmOutletCore::State::Releasing&&rig.core.fault()==
            "measured_path_through_body:"+std::string(side==0?"left:":"right:")+"torso",
            escapes?"an escaped measured arm cannot re-enter the volume":"measured history retains its best gap across ticks");
    }
    for(const bool walking:{false,true}) {
      Rig rig(model);rig.feedback.q[4]=-0.12;rig.feedback.q[11]=0.15;
      if(!walking)stationary(rig);
      check(rig.engage(),"legacy scope engages with its original clearance behavior");
      rig.follow=false;rig.feedback.q[4]=-0.10;rig.tick();rig.feedback.q[4]=-0.115;rig.tick();
      check(rig.core.state()==ArmOutletCore::State::Holding,
            "Qualified and Walking do not inherit the Integration measured-path guard");
      check(!rig.core.status(rig.feedback,rig.conditions,rig.now)["measured_collision_check_enabled"].asBool(),
            "legacy scopes do not claim to run the Integration measured-path check");
    }
  }
  {  // ---- planned-only Integration executes an admitted path without measured capsules
    Rig rig(planned_only_model,ArmAdmissionMode::Integration);stationary(rig);
    rig.feedback.native.stable_for_ns=0;
    const auto policy=rig.core.status(rig.feedback,rig.conditions,rig.now);
    check(!policy["measured_collision_check_enabled"].asBool()&&policy["collision_policy"]=="planned_only"&&
          !policy["controller"]["measured_collision_check_enabled"].asBool()&&
          policy["controller"]["collision_policy"]=="planned_only",
          "disabled measured collision checking is visible before engagement");
    check(rig.engage(),"planned-only Integration engages");
    check(rig.move(rig.request("planned-only-execute",0.02,1.0))["accepted"].asBool(),
          "a checked trajectory is admitted with measured capsule checking disabled");
    rig.follow=false;
    for(const double roll:{-0.10,-0.12,-0.10,-0.115}) {
      rig.feedback.q[4]=roll;rig.tick();
      check(rig.core.state()==ArmOutletCore::State::Moving&&rig.core.fault().empty()&&
            rig.core.query("planned-only-execute")["status"]=="executing",
            "measured envelope entry and deepening do not interrupt a planned-only trajectory");
    }
    rig.feedback.q[4]=0;rig.follow=true;rig.seconds(2.0);
    check(rig.core.query("planned-only-execute")["status"]=="finished"&&rig.core.fault().empty(),
          "the admitted trajectory finishes once measured joints reach its target");
    auto blocked=rig.request("planned-only-blocked",0,1.0);
    for(Json::ArrayIndex step=0;step<blocked["points"].size();++step)
      blocked["points"][step][1]=rig.core.command()[4]-0.15*(step+1)/4;
    const auto rejected=rig.move(blocked);
    check(rejected["error"]=="path_through_body"&&rejected["blocking"]=="torso"&&
          rig.core.state()==ArmOutletCore::State::Holding,
          "planned-only never bypasses trajectory admission's body-clearance check");
    const auto guarded=[&](const std::function<void(Rig&)> &change,const std::string &reason) {
      Rig guarded_rig(planned_only_model,ArmAdmissionMode::Integration);stationary(guarded_rig);
      check(guarded_rig.engage(),"planned-only engages before a real-time protection test");
      guarded_rig.follow=false;guarded_rig.feedback.q[4]=-0.1;change(guarded_rig);guarded_rig.tick();
      check(guarded_rig.core.state()==ArmOutletCore::State::Releasing&&guarded_rig.core.fault()==reason,
            "disabled measured capsules retain the independent "+reason+" protection");
    };
    guarded([](Rig&r){r.conditions.takeover=true;},"manual_takeover");
    guarded([](Rig&r){r.conditions.flags|=Paused;},"paused");
    guarded([](Rig&r){r.feedback.native.valid=false;},"native_reference_invalid");
    guarded([](Rig&r){r.feedback_alive=false;r.feedback.stamp_ns=r.now-101*kMs;},"joint_state_stale");
    guarded([&](Rig&r){r.feedback.q[6]=planned_only_model.upper(6)+0.001;},"joint_limit");
    guarded([&](Rig&r){r.feedback.dq[6]=planned_only_model.limits().max_joint_speed+0.001;},"joint_velocity_limit");
    guarded([&](Rig&r){r.feedback.tau_est[8]=planned_only_model.control().torque_limit[8]+0.001;},"measured_torque_limit");
    guarded([&](Rig&r){r.feedback.q[6]-=planned_only_model.control().tracking_error_rad+0.00001;},"stationary_tracking_error");
    guarded([&](Rig&r){r.feedback.leg_dq[0]=planned_only_model.control().integration_body_leg_velocity_rad_s+0.00001;},"body_leg_velocity");
    guarded([&](Rig&r){r.feedback.imu_rpy[0]=planned_only_model.control().integration_body_roll_pitch_change_rad+0.00001;},"body_attitude_changed");
  }
  {  // ---- normal-gain Integration moves through more than one radian offline --
    for(const Model *trajectory_model:{&monitored_model,&planned_only_model})
    for(const bool native_target_follows:{false,true}) {
      const Model &model=*trajectory_model;
      Rig rig(model,ArmAdmissionMode::Integration);stationary(rig);
      rig.feedback.native.stable_for_ns=0;
      for(int i=0;i<kJoints;++i) {
        rig.feedback.native.kp[i]=18.0;rig.feedback.native.kd[i]=0.8;
        rig.feedback.native.q[i]=rig.feedback.q[i]+0.01;
        rig.feedback.native.dq[i]=0;rig.feedback.native.tau[i]=0.1;
        rig.feedback.tau_est[i]=0.28;
      }
      rig.simulate_native_dynamics=true;rig.native_arm_reference_follows=native_target_follows;
      check(rig.engage(),"Integration engages a native law with normal 18/0.8 gains");
      const Config anchor=rig.feedback.q;
      const Config frozen_kp=rig.last.kp,frozen_kd=rig.last.kd,frozen_ff=rig.last.tau;
      const auto shoulders=[&](const std::string &id,double delta) {
        auto request=rig.request(id,0,3.0);
        for(Json::ArrayIndex step=0;step<request["points"].size();++step) {
          request["points"][step][0]=rig.core.command()[3]+delta*(step+1)/4;
        }
        return request;
      };
      const auto accepted=rig.move(shoulders("large-range",-1.2));
      check(accepted["accepted"].asBool(),
            "Integration admits a collision-checked 1.2 rad trajectory at model-safe speed: "+compactJson(accepted));
      double highest_dq=0;
      for(int step=0;step<250&&rig.core.query("large-range")["status"]=="executing";++step) {
        rig.tick();
        for(int i=0;i<kJoints;++i) {
          highest_dq=std::max(highest_dq,std::abs(rig.feedback.dq[i]));
          check(std::abs(rig.feedback.tau_est[i])<=model.control().torque_limit[i],
                "large-range simulated feedback respects the real model torque budget");
        }
        check(rig.last.kp==frozen_kp&&rig.last.kd==frozen_kd&&rig.last.tau==frozen_ff,
              "large-range movement never adapts frozen native gains or feedforward");
      }
      check(rig.core.query("large-range")["status"]=="finished"&&
            std::abs(rig.feedback.q[3]-anchor[3]+1.2)<0.01&&
            std::abs(rig.feedback.q[10]-anchor[10])<0.01,
            "actual simulated joints reach the complete 1.2 rad requested displacement");
      check(highest_dq>0.15&&highest_dq<=model.limits().max_joint_speed+1e-9,
            "active measured velocity can exceed engage-only stationarity without exceeding the model limit");
      check(rig.fastest<=model.limits().max_joint_speed*1.01+1e-6,
            "large-range commanded steps remain bounded by the model speed");
      const auto after=rig.core.status(rig.feedback,rig.conditions,rig.now);
      check(after["anchor_limit_rad"].isNull()&&after["tracking_limit_rad"].asDouble()==model.control().tracking_error_rad,
            "model range and tracking guard remain separately observable after full movement");
      check(after["controller"]["motion_range"]=="model_joint_limits",
            "controller summary exposes Integration range without requiring detailed native fields");
      if(!native_target_follows) {
        const double obsolete_native_torque=rig.feedback.native.tau[3]+
          rig.feedback.native.kp[3]*(rig.feedback.native.q[3]-rig.feedback.q[3])+
          rig.feedback.native.kd[3]*(rig.feedback.native.dq[3]-rig.feedback.dq[3]);
        check(std::abs(obsolete_native_torque-rig.feedback.tau_est[3])>1.0,
              "unused official arm targets are deliberately not mistaken for the active SDK torque law");
      }
      check(rig.move(shoulders("large-return",1.2))["accepted"].asBool(),"large-range return admitted");
      rig.seconds(5.0);
      check(rig.core.query("large-return")["status"]=="finished"&&
            std::abs(rig.feedback.q[3]-anchor[3])<0.01,"Integration can return from the full simulated excursion");
    }
  }
  {  // ---- model-range Integration retains trajectory, speed and physical guards
    Rig rig(model,ArmAdmissionMode::Integration);stationary(rig);rig.feedback.native.stable_for_ns=0;
    check(rig.engage(),"Integration engaged");
    const auto outside=rig.move(rig.request("outside-model",2.0,8.0));
    check(outside["error"]=="joint_limit","removing an anchor never removes physical joint limits");
    const auto fast=rig.move(rig.request("too-fast",0.2,0.1));
    check(fast["error"]=="joint_speed","Integration still rejects planned velocity beyond the model");
    rig.feedback.dq[6]=0.3;rig.tick();
    check(rig.core.state()==ArmOutletCore::State::Holding,"active velocity .3 is not engage-only instability");
    rig.feedback.dq[6]=model.limits().max_joint_speed+0.00001;rig.tick();
    check(rig.core.state()==ArmOutletCore::State::Releasing&&rig.core.fault()=="joint_velocity_limit",
          "actual active velocity above the model causes immediate handback");
    Rig stationary_start(model,ArmAdmissionMode::Integration);stationary(stationary_start);
    stationary_start.feedback.native.stable_for_ns=0;stationary_start.feedback.dq[6]=0.3;
    check(stationary_start.core.engage(stationary_start.feedback,stationary_start.conditions,stationary_start.now)["error"]==
          "joint_velocity_not_stationary","Integration still requires stationary measured joints at engagement");
    Rig output_torque(model,ArmAdmissionMode::Integration);stationary(output_torque);
    output_torque.feedback.native.stable_for_ns=0;output_torque.feedback.native.kp[8]=18;
    output_torque.feedback.tau_est[8]=0.234;
    check(output_torque.engage(),"normal-gain wrist output engaged");
    output_torque.feedback.q[8]-=0.29;output_torque.tick();
    check(output_torque.core.state()==ArmOutletCore::State::Releasing&&output_torque.core.fault()=="native_total_torque_limit",
          "a model-safe tracking error cannot bypass the tighter complete wrist torque budget");
    Rig outside_measured(model,ArmAdmissionMode::Integration);stationary(outside_measured);
    outside_measured.feedback.native.stable_for_ns=0;check(outside_measured.engage(),"Integration engaged");
    outside_measured.feedback.q[6]=model.upper(6)+0.00001;outside_measured.tick();
    check(outside_measured.core.state()==ArmOutletCore::State::Releasing&&outside_measured.core.fault()=="joint_limit",
          "actual measured joints outside the model cause handback before the tracking guard can obscure it");
    Rig qualified(model);stationary(qualified);check(qualified.engage(),"Qualified native engaged");
    const auto qualified_status=qualified.core.status(qualified.feedback,qualified.conditions,qualified.now);
    check(qualified_status["controller"]["motion_range"]=="engage_anchor"&&
          qualified_status["anchor_limit_rad"]==0.05&&qualified_status["tracking_limit_rad"]==0.05,
          "Qualified retains its distinct qualification range and tracking limits");
    qualified.feedback.dq[6]=0.15001;qualified.tick();
    check(qualified.core.state()==ArmOutletCore::State::Releasing&&qualified.core.fault()=="joint_velocity_limit",
          "Qualified active reference qualification still rejects velocity above .15");
    Rig inactive(model,ArmAdmissionMode::Integration);stationary(inactive);
    inactive.feedback.native.stable_for_ns=0;
    check(inactive.core.status(inactive.feedback,inactive.conditions,inactive.now)["controller"]["motion_range"]=="model_joint_limits",
          "Integration model range is visible even before engagement");
    Rig walking(model);check(walking.engage(),"Walking engaged");
    check(walking.core.status(walking.feedback,walking.conditions,walking.now)["controller"]["motion_range"]=="model_joint_limits",
          "Walking keeps full model range regardless of the native qualification default");
  }
  {  // ---- a .04 native request must visibly reach, inside its .01 tolerance ---
    Rig immobile(model);stationary(immobile);check(immobile.engage(),"native PD engaged");
    immobile.follow=false;
    check(immobile.move(immobile.request("native-immobile",0.04,0.4))["accepted"].asBool(),"small native move admitted");
    immobile.seconds(0.9);
    check(immobile.core.query("native-immobile")["status"]=="executing"&&
          std::abs(immobile.core.command()[6]-immobile.feedback.q[6]-0.04)<1e-9,
          "an entirely immobile arm inside the old .1 tolerance is not a native arrival");
    immobile.seconds(model.control().arrival_wait_s);
    check(immobile.core.query("native-immobile")["status"]=="interrupted"&&
          !immobile.core.query("native-immobile")["ok"].asBool(),"native arrival timeout cannot become finished");
    Rig lagging(model);stationary(lagging);check(lagging.engage(),"native PD engaged");
    lagging.follow=false;
    check(lagging.move(lagging.request("native-lagging",0.04,0.4))["accepted"].asBool(),"small native move admitted");
    lagging.seconds(0.9);
    check(lagging.core.query("native-lagging")["status"]=="executing","native move waits for measured motion");
    lagging.follow=true;lagging.seconds(0.2);
    check(lagging.core.query("native-lagging")["status"]=="finished"&&
          std::abs(lagging.core.command()[6]-lagging.feedback.q[6])<=0.01,
          "native move finishes only after actual joints catch up within .01 rad");
  }
  {  // ---- every native guard releases on the very next tick, without a reset ---
    const auto releases=[&](const std::function<void(Rig&)> &change,const std::string &reason) {
      Rig rig(model);stationary(rig);check(rig.engage(),"native PD engaged");
      const Config kp=rig.last.kp,kd=rig.last.kd,tau=rig.last.tau;
      check(rig.move(rig.request("native-guard",0.02,1.0))["accepted"].asBool(),"native guard move started");
      change(rig);rig.tick();
      check(rig.core.state()==ArmOutletCore::State::Releasing&&rig.core.fault()==reason,
            "immediate native handback: "+reason);
      check(rig.core.query("native-guard")["status"]=="interrupted"&&rig.last.weight<1.0,
            "native guard closes the receipt and starts fast weight release");
      check(rig.last.kp==kp&&rig.last.kd==kd&&rig.last.tau==tau&&rig.last.native_pd,
            "native guard never replaces holding torque or gains with zeros");
      check(rig.core.status(rig.feedback,rig.conditions,rig.now)["tracking_resets"]==0,
            "native guard never invokes Walking tracking resets");
    };
    releases([](Rig&r){r.feedback.q[6]-=0.05001;},"stationary_tracking_error");
    releases([](Rig&r){r.feedback.leg_dq[0]=0.15001;},"body_leg_velocity");
    releases([](Rig&r){r.feedback.leg_q[0]+=0.08001;},"body_leg_displacement");
    releases([](Rig&r){r.feedback.imu_gyro[2]=0.35001;},"body_angular_velocity");
    releases([](Rig&r){r.feedback.imu_rpy[0]+=0.05001;},"body_attitude_changed");
    releases([](Rig&r){r.feedback.native.valid=false;},"native_reference_invalid");
    releases([](Rig&r){r.feedback.native.stable_for_ns=0;},"native_reference_unstable");
    releases([](Rig&r){r.native_alive=false;r.feedback.native.stamp_ns=r.now-101*kMs;},"native_reference_stale");
    releases([](Rig&r){r.feedback.native.q[1]+=0.01001;},"native_reference_changed");
    releases([](Rig&r){r.feedback.native.dq[1]+=0.05001;},"native_reference_changed");
    releases([](Rig&r){r.feedback.native.tau[1]+=0.10001;},"native_reference_changed");
    releases([](Rig&r){r.feedback.native.kp[1]+=0.00010001;},"native_reference_changed");
    releases([](Rig&r){r.feedback.native.kd[1]+=0.00010001;},"native_reference_changed");
    releases([](Rig&r){r.conditions.fsm_id=803;},"stationary_mode_changed");
    releases([](Rig&r){r.conditions.fsm_mode=1;},"stationary_mode_changed");
    releases([](Rig&r){r.conditions.controller_state=static_cast<std::uint8_t>(ControllerState::Walking);
      r.conditions.flags=Fusion|Ready;},"stationary_mode_changed");
    Rig walking(model);check(walking.engage(),"Walking engaged without native qualification");
    stationary(walking);walking.tick();
    check(walking.core.state()==ArmOutletCore::State::Releasing&&walking.core.fault()=="controller_scope_changed",
          "Walking gains cannot be inherited by a newly entered stationary mode");
  }
  {  // ---- native Engaging, Holding and Moving all yield to operator input -----
    for(int phase=0;phase<3;++phase)for(int block=0;block<4;++block) {
      Rig rig(model);stationary(rig);
      if(phase==0) {
        check(rig.core.engage(rig.feedback,rig.conditions,rig.now)["accepted"].asBool(),"native engaging");rig.tick();
      } else {
        check(rig.engage(),"native held");
        if(phase==2)check(rig.move(rig.request("operator-native",0.02,1.0))["accepted"].asBool(),"native moving");
      }
      if(block==0)rig.conditions.flags|=Paused;
      else if(block==1)rig.conditions.flags|=ManualLatched;
      else if(block==2)rig.conditions.flags|=RemoteActive;
      else rig.conditions.takeover=true;
      rig.tick();
      check(rig.core.state()==ArmOutletCore::State::Releasing&&
            rig.core.fault()==(block==0?"paused":"manual_takeover"),
            "all active native states promptly yield to pause and both handheld sources");
    }
  }
  {  // ---- adapter write faults fast-release and native zero tails are evidenced
    Rig rig(model);stationary(rig);check(rig.engage(),"native PD engaged");
    check(rig.move(rig.request("write-fault",0.02,1.0))["accepted"].asBool(),"native move started");
    rig.core.faultRelease("arm_command_not_published",rig.wall);
    check(rig.core.state()==ArmOutletCore::State::Releasing&&rig.core.query("write-fault")["status"]=="interrupted",
          "an adapter write fault ends native motion before the next control tick");
    const auto kp=rig.last.kp,kd=rig.last.kd,tau=rig.last.tau;
    int zeros=0;std::int64_t first_zero=0,last_zero=0;
    for(int tick=0;tick<100&&rig.core.state()!=ArmOutletCore::State::Released;++tick) {
      rig.tick();
      if(rig.last.publish&&rig.last.weight==0) {
        if(!first_zero)first_zero=rig.now;
        last_zero=rig.now;++zeros;
        check(rig.last.native_pd&&rig.last.kp==kp&&rig.last.kd==kd&&rig.last.tau==tau,
              "zero-weight native tail retains its exact frozen PD law");
      }
    }
    check(zeros>=12&&last_zero-first_zero>=220*kMs&&!rig.core.nativePdActive(),
          "50Hz native handback provides at least twelve zero frames spanning .22 seconds");
    Rig shortening(model);stationary(shortening);check(shortening.engage(),"native PD engaged");
    shortening.core.release("alice","ordinary",true,shortening.wall);shortening.tick();
    const double before=shortening.last.weight;
    shortening.core.faultRelease("arm_command_not_published",shortening.wall);
    shortening.core.faultRelease("arm_command_not_published",shortening.wall);
    shortening.tick();
    check(before-shortening.last.weight>=0.02/model.control().fast_release_s-1e-9,
          "a write failure during a slow release shortens it without restarting its weight");
  }
  {  // ---- a move: follows the waypoints, within the speed limit, ends at rest --
    Rig rig(model);
    check(rig.engage(),"engaged");
    auto refused=rig.core.move(rig.request("early",0.4,1.0),Feedback{},rig.conditions,rig.now,rig.wall);
    check(refused["error"]=="joint_state_unavailable","a move needs joint feedback");
    const double start=rig.core.command()[6];
    const Json::Value first=rig.request("m1",0.6,1.6);
    Json::Value start_pose=first["start"];
    auto accepted=rig.move(first);
    check(accepted["accepted"].asBool()&&accepted["status"]=="executing"&&accepted["points"].asUInt()==4&&
          std::abs(accepted["duration_s"].asDouble()-1.6)<1e-9,"move accepted");
    check(rig.move(rig.request("m2",0.1,1.0))["error"]=="arm_move_active","one move at a time");
    Json::Value same=rig.request("m1",0.6,1.6);
    for(int i=0;i<14;++i)same["start"][i]=start_pose[i];
    for(int step=0;step<4;++step)for(int i=0;i<14;++i)same["points"][step][i]=first["points"][step][i];
    check(rig.move(same)["replayed"].asBool()&&rig.core.state()==ArmOutletCore::State::Moving,
          "an identical retry returns the receipt and does not restart the move");
    rig.tick();
    check(rig.core.state()==ArmOutletCore::State::Moving&&rig.last.q[6]>start&&rig.last.q[6]-start<0.002,
          "the move starts gently");
    rig.seconds(0.6);
    check(rig.last.q[6]>start+0.15&&rig.last.q[6]<start+0.5&&rig.core.query("m1")["remaining_s"].asDouble()>0,
          "midway along the path");
    check(rig.last.q[3]==rig.core.command()[3]&&rig.last.q[0]==rig.feedback.q[0],"joints not in the request stay put");
    rig.seconds(2.0);
    check(rig.core.state()==ArmOutletCore::State::Holding,"the arm holds at the end");
    check(std::abs(rig.core.command()[6]-(start+0.6))<1e-9&&std::abs(rig.core.command()[13]-(start+0.6))<1e-9,
          "the last waypoint is reached exactly");
    const auto done=rig.core.query("m1");
    check(done["status"]=="finished"&&done["reason"]=="arrived"&&done["ok"].asBool()&&done["found"].asBool()&&
          done.isMember("ended_wall_ns"),"finished receipt");
    check(rig.fastest<=limit*1.02,"no joint is ever commanded faster than the limit");
    // The same id again: with other content it conflicts, and it never runs twice.
    const auto conflict=rig.move(rig.request("m1",0.2,1.0));
    check(conflict["error"]=="request_id_conflict"&&rig.core.state()==ArmOutletCore::State::Holding,
          "the same id with other waypoints conflicts and starts nothing");
    check(!rig.core.query("nobody")["found"].asBool(),"unknown query");
  }
  {  // ---- what a trajectory must satisfy -----------------------------------
    Rig rig(model);
    check(rig.engage(),"engaged");
    auto fast=rig.request("fast",1.0,0.5);
    check(rig.move(fast)["error"]=="joint_speed"&&rig.core.query("fast")["joint"]=="left_elbow","faster than the joint speed limit");
    auto beyond=rig.request("beyond",1.9,6.0);
    auto reply=rig.move(beyond);
    check(reply["error"]=="joint_limit"&&reply["joint"]=="left_elbow","beyond a joint limit");
    auto shifted=rig.request("shifted",0.2,1.0);shifted["start"][3]=shifted["start"][3].asDouble()+0.2;
    check(rig.move(shifted)["error"]=="start_mismatch","planned from another pose than the commanded one");
    auto empty=rig.request("empty",0.2,1.0);empty["points"]=Json::Value(Json::arrayValue);empty["dt"]=Json::Value(Json::arrayValue);
    check(rig.move(empty)["error"]=="invalid_arm_trajectory","no waypoints");
    auto ragged=rig.request("ragged",0.2,1.0);ragged["dt"].append(0.1);
    check(rig.move(ragged)["error"]=="invalid_arm_trajectory","times and waypoints differ in count");
    auto shortp=rig.request("short",0.2,1.0);shortp["points"][0].append(0.0);
    check(rig.move(shortp)["error"]=="invalid_arm_trajectory","a waypoint is not 14 angles");
    auto instant=rig.request("instant",0.001,1.0);instant["dt"][0]=0.0;
    check(rig.move(instant)["error"]=="invalid_arm_trajectory","a zero-time segment");
    auto text=rig.request("text",0.2,1.0);text["points"][1][2]="x";
    check(rig.move(text)["error"]=="invalid_arm_trajectory","a non-numeric angle");
    auto many=rig.request("many",0.2,10.0,model.limits().max_points+1);
    check(rig.move(many)["error"]=="invalid_arm_trajectory","too many waypoints");
    auto slow=rig.request("slow",0.2,model.limits().max_duration_s+5,8);
    check(rig.move(slow)["error"]=="arm_move_too_long","too long");
    auto anonymous=rig.request("",0.2,1.0);
    check(rig.move(anonymous)["error"]=="invalid_request_identity","no id");
    // Left forearm swung across the chest (shoulder yaw is joint 5): refused by the body check.
    Json::Value chest=rig.request("chest",0.0,4.0,8);
    for(int step=0;step<8;++step) {
      chest["points"][step][2]=rig.core.command()[5]-1.3*(step+1)/8.0;
      chest["points"][step][3]=rig.core.command()[6]-1.2*(step+1)/8.0;
    }
    reply=rig.move(chest);
    check(reply["error"]=="path_through_body"&&(reply["blocking"]=="torso"||reply["blocking"]=="chest_devices"),
          "a path into the body is refused whatever the client checked");
    check(rig.core.state()==ArmOutletCore::State::Holding&&rig.fastest==0,"no refused request moved anything");
    check(rig.core.query("chest")["status"]=="rejected","refusals are remembered under their id");
  }
  {  // ---- handheld input: stop and keep holding ------------------------------
    Rig rig(model);
    check(rig.engage(),"engaged");
    const double start=rig.core.command()[6];
    check(rig.move(rig.request("held",0.8,2.0))["accepted"].asBool(),"move accepted");
    rig.seconds(0.8);
    const double before=rig.last.q[6];
    rig.conditions.takeover=true;
    rig.tick();
    check(rig.core.query("held")["status"]=="interrupted"&&rig.core.query("held")["reason"]=="manual_takeover",
          "the receipt is final at once");
    rig.seconds(0.6);
    check(rig.core.state()==ArmOutletCore::State::Holding&&rig.last.weight==1.0,"the arms are still held, not released");
    check(rig.last.q[6]>before&&rig.last.q[6]<start+0.8-0.05,"the arm coasted to a stop short of the target");
    const double stopped=rig.last.q[6];
    rig.seconds(0.5);
    check(rig.last.q[6]==stopped,"and stays there");
    check(rig.fastest<=limit*1.02,"stopping never exceeds the speed limit");
    check(rig.move(rig.request("during",0.1,1.0))["error"]=="manual_takeover","no new move during a takeover");
    check(rig.core.status(rig.feedback,rig.conditions,rig.now)["hold"]=="manual_takeover","the hold is reported");
    rig.conditions.takeover=false;
    check(rig.move(rig.request("after",0.1,1.0))["accepted"].asBool(),"moves resume when the handheld is neutral");
  }
  {  // ---- software pause and the outlet's own takeover flags behave the same ---
    for(const auto &item:{std::make_pair(std::uint32_t(Fusion|Paused),std::string("paused")),
                          std::make_pair(std::uint32_t(Fusion|ManualLatched),std::string("manual_takeover")),
                          std::make_pair(std::uint32_t(Fusion|RemoteActive),std::string("manual_takeover"))}) {
      Rig rig(model);
      check(rig.engage(),"engaged");
      check(rig.move(rig.request("p",0.8,2.0))["accepted"].asBool(),"move accepted");
      rig.seconds(0.5);
      rig.conditions.flags=item.first;
      rig.seconds(0.6);
      check(rig.core.query("p")["reason"]==item.second&&rig.core.state()==ArmOutletCore::State::Holding&&
            rig.last.weight==1.0,"stopped and held: "+item.second);
    }
  }
  {  // ---- cancel: owner-scoped, immediate receipt, smooth stop -----------------
    Rig rig(model);
    check(rig.engage(),"engaged");
    check(rig.move(rig.request("c",0.8,2.0))["accepted"].asBool(),"move accepted");
    rig.seconds(0.6);
    check(!rig.core.cancel("bob","","stop",rig.wall)["cancelled"].asBool()&&rig.core.state()==ArmOutletCore::State::Moving,
          "another owner cannot stop the move");
    const auto cancelled=rig.core.cancel("alice","","robot_stop",rig.wall);
    check(cancelled["cancelled"].asBool()&&rig.core.query("c")["status"]=="cancelled"&&
          rig.core.query("c")["reason"]=="robot_stop","owner stop");
    rig.seconds(0.6);
    check(rig.core.state()==ArmOutletCore::State::Holding&&rig.last.weight==1.0&&rig.fastest<=limit*1.02,"held after the stop");
    rig.core.cancel("alice","late","fence",rig.wall);
    const auto late=rig.move(rig.request("late",0.1,1.0));
    check(!late["accepted"].asBool()&&late["reason"]=="cancelled_before_acceptance"&&
          rig.core.state()==ArmOutletCore::State::Holding,"a request cancelled before arrival never runs");
    check(!rig.core.cancel("","","x",rig.wall)["ok"].asBool(),"a cancel needs an owner");
  }
  {  // ---- the official controller leaves its walking state: give the arms back at once
    Rig rig(model);
    check(rig.engage(),"engaged");
    check(rig.move(rig.request("d",0.8,2.0))["accepted"].asBool(),"move accepted");
    rig.seconds(0.5);
    rig.conditions.controller_state=static_cast<std::uint8_t>(ControllerState::NotWalking);rig.conditions.fsm_id=1;
    rig.tick();
    check(rig.core.state()==ArmOutletCore::State::Releasing&&rig.core.query("d")["reason"]=="controller_not_ready",
          "released on the next tick");
    const double frozen=rig.last.q[6];
    rig.seconds(model.control().fast_release_s+0.02);
    check(rig.last.publish&&rig.last.weight==0.0&&rig.last.q[6]==frozen,"the weight is down within the fast ramp, pose frozen");
    rig.seconds(0.5);
    check(!rig.last.publish&&rig.core.state()==ArmOutletCore::State::Released&&!rig.core.holdsArms(),
          "weight zero is repeated, then the outlet goes silent");
    check(rig.core.status(rig.feedback,rig.conditions,rig.now)["fault"]=="controller_not_ready","the reason stays visible");
    check(rig.move(rig.request("x",0.1,1.0))["error"]=="arm_not_engaged","moves need the arms to be taken again");
    rig.conditions.controller_state=static_cast<std::uint8_t>(ControllerState::Walking);
    rig.feedback.q[6]+=0.3;  // the official controller moved the arm meanwhile
    check(rig.engage()&&rig.core.command()[6]==rig.feedback.q[6],"taking again starts from the new measured pose");
    check(!rig.core.status(rig.feedback,rig.conditions,rig.now).isMember("fault"),"a fresh engage clears the fault");
  }
  {  // ---- released controller, lost outlet status, lost joint state ------------
    Rig rig(model);
    check(rig.engage(),"engaged");
    rig.conditions.controller_state=static_cast<std::uint8_t>(ControllerState::Released);
    rig.tick();
    check(rig.core.state()==ArmOutletCore::State::Releasing,"a released official controller ends arm control");

    Rig lost(model);
    check(lost.engage(),"engaged");
    lost.status_alive=false;
    lost.seconds(model.control().status_stale_s-0.1);
    check(lost.core.state()==ArmOutletCore::State::Holding,"a short gap in the outlet status is tolerated");
    lost.seconds(0.3);
    check(lost.core.state()==ArmOutletCore::State::Releasing&&lost.core.fault()=="controller_status_lost",
          "without the outlet nobody watches the controller: give the arms back");

    Rig blind(model);
    check(blind.engage(),"engaged");
    check(blind.move(blind.request("b",0.8,2.0))["accepted"].asBool(),"move accepted");
    blind.seconds(0.5);
    blind.feedback_alive=false;
    blind.seconds(0.5);
    check(blind.core.query("b")["reason"]=="joint_state_stale"&&blind.core.state()==ArmOutletCore::State::Holding&&
          blind.last.weight==1.0,"stale joint state stops the move and holds");
    blind.seconds(0.7);
    check(blind.core.state()==ArmOutletCore::State::Releasing&&blind.core.fault()=="joint_state_lost",
          "joint state gone for a second: give the arms back");
    blind.seconds(1.5);
    check(blind.core.state()==ArmOutletCore::State::Released,"released without feedback, on the clock alone");
  }
  {  // ---- the arm does not follow its command ---------------------------------
    Rig rig(model);
    check(rig.engage(),"engaged");
    check(rig.move(rig.request("t",0.8,2.0,4))["accepted"].asBool(),"move accepted");
    rig.follow=false;  // something holds the arm
    rig.seconds(2.0);
    check(rig.core.query("t")["status"]=="interrupted"&&rig.core.query("t")["reason"]=="tracking_error",
          "the move is given up");
    check(rig.core.state()==ArmOutletCore::State::Holding&&rig.core.command()[6]==rig.feedback.q[6],
          "the command drops back to where the arm is, instead of pushing on");
    check(rig.core.query("t")["max_tracking_error_rad"].asDouble()>=model.control().tracking_error_rad,
          "the receipt records how far it was off");
    check(rig.core.status(rig.feedback,rig.conditions,rig.now)["fault"]=="tracking_error","fault reported");
    rig.follow=true;
    check(rig.move(rig.request("again",0.2,1.0))["accepted"].asBool(),"the arm can be commanded again");
    rig.seconds(2.0);
    check(rig.core.query("again")["status"]=="finished","and moves normally once free");
    check(rig.core.fault().empty()&&!rig.core.status(rig.feedback,rig.conditions,rig.now).isMember("fault"),
          "a move that arrives clears the tracking fault");
  }
  {  // ---- "arrived" means the arm is there, not the command -------------------
    Rig rig(model);
    check(rig.engage(),"engaged");
    const double start=rig.core.command()[6];
    rig.follow=false;  // the arm is held back from the first tick
    // A short move: the command reaches its last waypoint before the tracking watchdog would trip.
    check(rig.move(rig.request("short",0.16,0.4))["accepted"].asBool(),"move accepted");
    rig.seconds(0.9);
    check(rig.core.state()==ArmOutletCore::State::Moving&&rig.core.query("short")["status"]=="executing"&&
          std::abs(rig.core.command()[6]-(start+0.16))<1e-9,
          "the command is at the last waypoint but the move is not reported finished");
    rig.seconds(model.control().arrival_wait_s);
    const auto receipt=rig.core.query("short");
    check(receipt["status"]=="interrupted"&&receipt["reason"]=="tracking_error"&&!receipt["ok"].asBool(),
          "an arm that never got there is not reported as arrived");
    check(rig.core.state()==ArmOutletCore::State::Holding&&rig.core.command()[6]==rig.feedback.q[6]&&
          rig.core.fault()=="tracking_error","the command drops back to the measured pose");
    // A lagging arm that does get there within the wait is a normal arrival.
    Rig lagging(model);
    check(lagging.engage(),"engaged");
    lagging.follow=false;
    check(lagging.move(lagging.request("lag",0.16,0.4))["accepted"].asBool(),"move accepted");
    lagging.seconds(0.7);
    check(lagging.core.query("lag")["status"]=="executing","waiting for the arm");
    lagging.follow=true;
    lagging.seconds(0.2);
    check(lagging.core.query("lag")["status"]=="finished"&&lagging.core.state()==ArmOutletCore::State::Holding&&
          lagging.core.fault().empty(),"arrived once the measured joints caught up");
  }
  {  // ---- an arm that keeps being blocked is handed back ----------------------
    Rig rig(model);
    check(rig.engage(),"engaged");
    rig.follow=false;
    for(int attempt=0;attempt<kTrackingResetLimit;++attempt) {
      check(rig.core.state()==ArmOutletCore::State::Holding,"still held before attempt "+std::to_string(attempt));
      check(rig.move(rig.request("blocked"+std::to_string(attempt),0.6,1.5))["accepted"].asBool(),"move accepted");
      rig.seconds(1.6);
    }
    check(rig.core.state()==ArmOutletCore::State::Releasing&&rig.core.fault()=="arm_not_following",
          "after repeated tracking failures the arms go back to the official controller");
  }
  {  // ---- release, process exit and recovery after a kill ---------------------
    Rig rig(model);
    check(rig.engage(),"engaged");
    check(rig.move(rig.request("r",0.8,2.0))["accepted"].asBool(),"move accepted");
    rig.seconds(0.4);
    check(rig.core.release("bob","done",false,rig.wall)["error"]=="arm_move_active",
          "another owner's release does not interrupt a move");
    check(rig.core.release("alice","done",false,rig.wall)["accepted"].asBool(),"the mover releases");
    check(rig.core.query("r")["status"]=="cancelled"&&rig.core.query("r")["reason"]=="done","its move is closed");
    const double frozen=rig.last.q[6];
    rig.seconds(model.control().release_s+0.02);
    check(rig.last.weight==0.0&&rig.last.q[6]==frozen&&rig.largest_weight_step<=0.021/model.control().fast_release_s+1e-9,
          "the weight is blended out with the pose frozen");
    rig.seconds(0.5);
    check(rig.core.state()==ArmOutletCore::State::Released,"released");
    check(rig.core.release("alice","again",false,rig.wall)["accepted"].asBool(),"releasing twice is harmless");
    check(rig.engage(),"engaged again");
    check(rig.core.release("operator","operator_request",true,rig.wall)["accepted"].asBool(),"a forced release");

    Rig exiting(model);
    check(exiting.engage(),"engaged");
    check(exiting.move(exiting.request("e",0.8,2.0))["accepted"].asBool(),"move accepted");
    exiting.seconds(0.3);
    exiting.core.shutdown(exiting.wall);
    check(exiting.core.query("e")["reason"]=="arm_outlet_stopping"&&exiting.core.state()==ArmOutletCore::State::Releasing,
          "shutdown closes the move and starts the release");
    exiting.seconds(model.control().release_s+kReleaseTailTicks*0.02+0.06);
    check(!exiting.core.holdsArms(),"the release fits the supervisor's stop window");
    check(model.control().release_s+kReleaseTailTicks*0.02<1.5,"release ramp plus tail is well inside two seconds");

    Rig restarted(model);
    restarted.feedback.q[6]=0.9;
    check(restarted.core.recover(restarted.feedback,restarted.now)&&restarted.core.state()==ArmOutletCore::State::Releasing,
          "a restarted outlet takes over where the arms are");
    restarted.follow=false;
    restarted.tick();
    check(restarted.last.publish&&restarted.last.weight>0.9&&restarted.last.q[6]==0.9,
          "its first command holds the measured pose at nearly full weight");
    restarted.seconds(model.control().release_s+0.5);
    check(restarted.core.state()==ArmOutletCore::State::Released&&restarted.core.fault()=="recovered_after_restart",
          "and hands the arms back");
    Rig no_state(model);no_state.feedback.seen=false;
    check(!no_state.core.recover(no_state.feedback,no_state.now),"recovery needs joint state");
  }
  {  // ---- arms left behind by a killed predecessor ----------------------------
    // Joint state is there at once: taken where they are, handed back, marker may go.
    Rig rig(model);
    Recovery quick(true,false,rig.now);
    quick.step(rig.core,rig.feedback,rig.now,false);
    check(!quick.pending()&&!quick.failed()&&!quick.keepMarker()&&rig.core.state()==ArmOutletCore::State::Releasing,
          "recovered on the first step with joint state");

    // A serving outlet without joint state keeps waiting, however long, and keeps the marker meanwhile.
    Rig blind(model);blind.feedback.seen=false;
    Recovery patient(true,false,blind.now);
    patient.step(blind.core,blind.feedback,blind.now+kS,false);
    check(patient.pending()&&!patient.waiting(),"within its patience it just tries");
    patient.step(blind.core,blind.feedback,blind.now+60*kS,false);
    check(patient.pending()&&patient.waiting()&&!patient.failed(),"a serving outlet never gives up on held arms");
    blind.feedback.seen=true;blind.feedback.stamp_ns=blind.now+61*kS;
    patient.step(blind.core,blind.feedback,blind.now+61*kS,false);
    check(!patient.pending()&&!patient.failed()&&blind.core.state()==ArmOutletCore::State::Releasing,
          "it takes the arms back the moment the joints are visible");

    // Asked to exit before that happened: gives up, and the marker stays for the next start.
    Rig leaving(model);leaving.feedback.seen=false;
    Recovery interrupted(true,false,leaving.now);
    interrupted.step(leaving.core,leaving.feedback,leaving.now+kS,true);
    check(!interrupted.pending()&&interrupted.failed()&&interrupted.keepMarker(),
          "an exit before the hand-back keeps the predecessor's marker");

    // A fresh take by a client replaces the stale command: nothing is left to recover,
    // and no second take-and-release happens after that client releases.
    Rig taken(model);taken.feedback.stamp_ns=taken.now-kS;  // stale at start: recovery cannot run yet
    Recovery superseded(true,false,taken.now);
    superseded.step(taken.core,taken.feedback,taken.now,false);
    check(superseded.pending(),"still pending without fresh joint state");
    taken.tick();  // joint state arrives; a client's take is processed before the next recovery step
    check(taken.engage(),"a client takes the arms");
    superseded.step(taken.core,taken.feedback,taken.now,false);
    check(!superseded.pending()&&!superseded.failed()&&!superseded.keepMarker(),"superseded by the fresh take");
    taken.core.release("alice","done",false,taken.wall);
    taken.seconds(1.5);
    superseded.step(taken.core,taken.feedback,taken.now,false);
    check(taken.core.state()==ArmOutletCore::State::Released,"no recovery cycle after a normal release");

    // The operator's one-shot hand-back: gives up after its patience and says so.
    Rig once(model);once.feedback.seen=false;
    Recovery direct(false,true,once.now);
    direct.step(once.core,once.feedback,once.now+kS,false);
    check(direct.pending(),"the one-shot waits for joint state first");
    direct.step(once.core,once.feedback,once.now+3*kS,false);
    check(!direct.pending()&&direct.failed()&&!direct.keepMarker(),
          "without joint state it fails; it leaves no marker of its own behind");
    Recovery direct_leftover(true,true,once.now);
    direct_leftover.step(once.core,once.feedback,once.now+3*kS,false);
    check(direct_leftover.failed()&&direct_leftover.keepMarker(),"but a predecessor's marker is kept");
    Recovery none(false,false,once.now);
    none.step(once.core,once.feedback,once.now,false);
    check(!none.pending()&&!none.failed()&&once.core.state()==ArmOutletCore::State::Released,
          "a normal start has nothing to recover and takes nothing");
  }
  {  // ---- the wire protocol ---------------------------------------------------
    Rig rig(model);
    Json::Value request(Json::objectValue);request["v"]=1;request["seq"]=7;request["op"]="status";
    auto reply=handle(rig.core,request,rig.feedback,rig.conditions,rig.now,rig.wall);
    check(reply["ok"].asBool()&&reply["seq"]==7&&reply["op"]=="status"&&reply["arm"]["state"]=="released"&&
          reply["arm"]["q"].size()==17&&!reply["arm"].isMember("q_cmd"),"status reply");
    request["op"]="engage";
    reply=handle(rig.core,request,rig.feedback,rig.conditions,rig.now,rig.wall);
    check(reply["accepted"].asBool()&&reply["arm"]["state"]=="engaging","engage reply carries the new state");
    rig.seconds(1.2);
    auto move=rig.request("w",0.3,1.0);move["seq"]=8;
    reply=handle(rig.core,move,rig.feedback,rig.conditions,rig.now,rig.wall);
    check(reply["accepted"].asBool()&&reply["arm"]["trajectory"]["id"]=="w"&&reply["arm"]["trajectory"]["active"].asBool(),
          "move reply");
    Json::Value query(Json::objectValue);query["v"]=1;query["op"]="query";query["id"]="w";
    check(handle(rig.core,query,rig.feedback,rig.conditions,rig.now,rig.wall)["status"]=="executing","query reply");
    Json::Value cancel(Json::objectValue);cancel["v"]=1;cancel["op"]="cancel";cancel["owner"]="alice";cancel["id"]="";
    check(handle(rig.core,cancel,rig.feedback,rig.conditions,rig.now,rig.wall)["cancelled"].asBool(),"cancel reply");
    Json::Value release(Json::objectValue);release["v"]=1;release["op"]="release";release["owner"]="alice";
    check(handle(rig.core,release,rig.feedback,rig.conditions,rig.now,rig.wall)["arm"]["state"]=="releasing","release reply");
    Json::Value other(Json::objectValue);other["v"]=2;other["op"]="status";
    check(handle(rig.core,other,rig.feedback,rig.conditions,rig.now,rig.wall)["error"]=="unsupported_arm_protocol","protocol version");
    other["v"]=1;other["op"]="dance";
    check(handle(rig.core,other,rig.feedback,rig.conditions,rig.now,rig.wall)["error"]=="unknown_arm_operation","unknown operation");
    check(compactJson(handle(rig.core,request,rig.feedback,rig.conditions,rig.now,rig.wall)).size()<4000,
          "a reply fits comfortably in one datagram");
  }
  {  // ---- bounded receipts ----------------------------------------------------
    Rig rig(model);
    check(rig.engage(),"engaged");
    for(int i=0;i<300;++i)rig.move(rig.request("id"+std::to_string(i),5.0,0.1));  // each is refused and remembered
    check(!rig.core.query("id0")["found"].asBool()&&rig.core.query("id299")["found"].asBool(),
          "old receipts are forgotten, the newest kept");
  }
  std::cout<<"arm_outlet_core checks="<<checks<<"\n";
}
