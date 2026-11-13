#include "navigation_bridge/arm_outlet_core.hpp"
#include <iostream>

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
  bool follow{true},feedback_alive{true},status_alive{true};
  Output last;
  double fastest{0},largest_weight_step{0};
  int published{0};
  explicit Rig(const Model &m) : model(m),core(m) {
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
      if(status_alive)conditions.status_ns=now;
      const Output out=core.tick(feedback,conditions,now,wall);
      if(out.publish) {
        if(last.publish) {
          for(int j=0;j<kJoints;++j)fastest=std::max(fastest,std::abs(out.q[j]-last.q[j])/0.02);
          largest_weight_step=std::max(largest_weight_step,std::abs(out.weight-last.weight));
        }
        ++published;
        if(follow)for(int j=kWaist;j<kJoints;++j)feedback.q[j]=out.q[j];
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
}

int main(int argc,char **argv) {
  if(argc!=2){std::cerr<<"usage: test_arm_outlet_core MODEL.json\n";return 2;}
  const Model model=Model::load(argv[1],"rubber_hand");
  const double limit=model.limits().max_joint_speed;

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
