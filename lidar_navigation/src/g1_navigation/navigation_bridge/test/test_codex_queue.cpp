#include "navigation_bridge/codex_queue_adapter.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace navigation_bridge::waypoints;
namespace {
int checks=0;
void check(bool value,const char *description){++checks;if(!value)throw std::runtime_error(description);}
Json::Value point(std::string id,std::string waypoint,unsigned operation=2,std::string owner="alice",double x=1) {
  Json::Value value(Json::objectValue);
  value["owner_id"]=owner;value["request_id"]=id;value["kind"]="manage";
  value["operation"]=operation;value["waypoint_id"]=waypoint;value["x"]=x;value["y"]=0;
  value["has_yaw"]=false;value["yaw"]=0;value["before_id"]="";
  value["clear_intermediates"]=false;value["ids"]=Json::Value(Json::arrayValue);
  value["map_session_id"]="";value["control_epoch"]=999;
  value["reason"]="test";return value;
}
Json::Value single(std::string id,std::string owner="alice",double x=1) {
  auto value=point(id,id,2,owner,x);value.removeMember("request_id");
  value["goal_id"]=id;value["kind"]="submit";return value;
}
}

int main() {
  Queue queue;CodexQueueCore core(queue,"actual-session");
  auto a=point("request-a","a");
  check(core.manage(a)["accepted"].asBool(),"empty session and stale epoch metadata do not gate accepted point");
  auto generation=queue.generation(),revision=queue.revision();
  check(core.manage(a)["accepted"].asBool()&&queue.generation()==generation&&queue.revision()==revision,
        "lost receipt retry returns the original result without editing the queue");
  auto conflict=a;conflict["x"]=2;
  check(core.manage(conflict)["error"]=="request_id_conflict"&&queue.revision()==revision,
        "same request ID with different arguments cannot mutate queue");
  check(core.query("request-a")["map_session_id"]=="actual-session","receipt contains actual queue session");
  core.controllerState("actual-session",generation,true,true,0.4,"tracking");
  check(core.query("request-a")["status"]=="tracking"&&core.query("request-a")["progress"].asDouble()==0.4,
        "matched native controller report preserves tracking and progress query");
  core.controllerState("old-session",generation,true,true,9,"goal_reached");
  core.controllerState("actual-session",generation+1,true,true,8,"goal_reached");
  check(core.query("request-a")["progress"].asDouble()==0.4,"old controller identity cannot contaminate current progress");
  core.controllerState("actual-session",generation,true,true,0.5,"goal_reached");
  check(core.query("request-a")["status"]=="tracking"&&!queue.completed(),"controller reason text cannot prove arrival");

  check(core.manage(point("request-b","b",5,"alice",2))["accepted"].asBool(),"atomic append accepted");
  check(queue.active()->id=="a"&&queue.generation()==generation&&queue.intermediates().size()==1,
        "atomic append preserves executing final identity and generation");
  check(core.query("request-a")["status"]=="tracking"&&core.query("request-a")["progress"].asDouble()==0.5,
        "future route edit preserves active tracking receipt and progress");
  auto add=point("request-c","c",1,"alice",0.5);add["before_id"]="a";
  check(core.manage(add)["accepted"].asBool()&&queue.active()->id=="c","before_id inserts at requested index");
  auto after_insert=queue.generation();
  auto bad=point("bad-before","bad",1);bad["before_id"]="unknown";
  revision=queue.revision();
  check(!core.manage(bad)["accepted"].asBool()&&queue.revision()==revision&&queue.generation()==after_insert,
        "unknown insertion anchor rejects atomically");
  auto remove_final=point("remove-final","",3);remove_final["ids"].append("b");
  check(!core.manage(remove_final)["accepted"].asBool()&&queue.hasFinal(),"old REMOVE_IDS cannot remove final");

  auto generation_before_reached=queue.generation();
  check(queue.reached(generation_before_reached),"controller progresses matched current point");
  core.onChanged("goal_reached");
  check(core.query("request-c")["status"]=="reached"&&core.query("request-a")["status"]=="accepted",
        "only matched progress marks previous active request reached");
  check(!queue.reached(generation_before_reached),"stale completion cannot skip another point");
  core.onChanged("goal_reached");
  check(core.query("request-a")["status"]=="accepted","duplicate changed notification does not invent arrival");
  check(queue.reached(queue.generation()),"reach promoted old final");core.onChanged("goal_reached");
  check(queue.reached(queue.generation()),"reach final");core.onChanged("goal_reached");
  check(core.query("request-b")["status"]=="reached"&&queue.completed(),"completion retained in receipt");
  revision=queue.revision();core.manage(a);
  check(queue.completed()&&queue.revision()==revision,"retry after arrival never replays motion");

  check(core.manage(point("request-d","d",5))["accepted"].asBool()&&queue.intermediates().empty(),
        "append after final completion starts directly without replay");
  core.manage(point("staged-1","s1",1));core.manage(point("staged-2","s2",1));
  core.manage(point("staged-3","s3",1));core.manage(point("staged-4","s4",1));
  revision=queue.revision();generation=queue.generation();
  check(!core.manage(point("full-append","overflow",5))["accepted"].asBool()&&
        queue.revision()==revision&&queue.generation()==generation&&queue.finalGoal().id=="d",
        "append capacity rejection leaves route and execution untouched");

  auto reset=point("bob-final","d",2,"bob",9);reset["clear_intermediates"]=true;
  check(core.manage(reset)["accepted"].asBool()&&queue.intermediates().empty(),"clear=true resets prior route atomically");
  check(core.query("request-d")["status"]=="superseded","same logical ID replacing another request supersedes old receipt");
  check(!core.cancel("alice","","old owner stop")["cancelled"].asBool()&&queue.hasFinal(),
        "stopping old owner does not remove replacement owned by another owner");
  check(!core.cancel("alice","bob-final","wrong owner")["cancelled"].asBool()&&queue.hasFinal(),
        "targeted cancel cannot cross owner boundary");
  check(core.cancel("bob","bob-final","stop")["cancelled"].asBool()&&!queue.hasFinal(),
        "targeted current-owner cancellation removes the correct point");
  check(core.query("bob-final")["status"]=="cancelled"&&!core.query("bob-final")["accepted"].asBool(),
        "cancelled receipt is definitive and cannot look accepted");
  check(!core.manage(reset)["accepted"].asBool()&&!queue.hasFinal(),"late duplicate after stop cannot restart");

  core.cancel("alice","late-id","fence unknown");
  check(core.query("late-id")["found"].asBool()&&core.query("late-id")["status"]=="cancelled",
        "unknown cancellation creates a receipt tombstone");
  check(!core.submit(single("late-id"))["accepted"].asBool()&&!queue.hasFinal(),"late submission respects tombstone");
  check(!core.query("not-sent")["found"].asBool(),"absent receipt is reported as unknown");

  core.submit(single("fresh"));generation=queue.generation();
  check(core.submit(single("fresh"))["accepted"].asBool()&&queue.generation()==generation,
        "single-goal retry is also deduplicated");
  std::string reason;
  queue.add(Item{"native-intermediate",0,0,0,0},reason);core.onChanged(reason);
  check(core.query("fresh")["status"]=="queued","native ADD preserves ownership of retained former active final");
  auto external=queue.finalGoal();queue.setFinal(external,reason,false);
  core.noteExternalReplacement({external.id});core.onChanged(reason);
  check(core.query("fresh")["status"]=="superseded","external same-pose replacement invalidates old ownership");
  check(!core.cancel("alice","fresh","stop old binding")["cancelled"].asBool()&&queue.hasFinal(),
        "old owner cannot cancel external replacement with same point ID");

  core.submit(single("manual-before"));core.bridgeState(true,false,false);
  check(!queue.hasFinal()&&!core.acceptsGoals(),"manual latch clears queue and blocks new Codex goals");
  check(core.query("manual-before")["status"]=="cancelled","manual stop is not reported as arrival");
  check(!core.submit(single("manual-rejected"))["accepted"].asBool(),"manual latch blocks point write");
  check(!core.resume(),"resume cannot bypass a manual latch");
  core.bridgeState(false,false,false);
  check(core.acceptsGoals()&&!queue.hasFinal(),"release does not replay cleared motion");
  check(!core.submit(single("manual-rejected"))["accepted"].asBool(),"retry of rejected request cannot become a fresh command");
  core.submit(single("pause-before"));core.pause();
  check(!queue.hasFinal()&&!core.acceptsGoals(),"explicit pause clears and holds");
  core.bridgeState(false,false,false);check(!core.acceptsGoals(),"bridge release does not undo explicit pause");
  check(core.resume()&&!queue.hasFinal()&&core.acceptsGoals(),"explicit resume unlocks without replay");
  core.submit(single("sdk-before"));core.bridgeState(false,false,true);
  check(!queue.hasFinal()&&!core.resume(),"SDK pause retains precedence");
  core.pause();core.bridgeState(true,false,true);
  core.confirmedResume();
  check(core.acceptsGoals()&&!queue.hasFinal(),"SDK-confirmed resume clears local and acknowledged SDK latches without replay");
  core.bridgeState(false,true,false);core.confirmedResume();
  check(!core.acceptsGoals(),"SDK confirmation does not invent a cleared active remote observation");

  core.bridgeState(false,false,false);core.submit(single("before-recovery"));
  const auto old_map_session=core.state()["map_session_id"].asString();
  queue.clear();core.onChanged("lio_recovery");
  const auto recovered_map_session=core.state()["map_session_id"].asString();
  check(recovered_map_session!=old_map_session,"LIO recovery changes observation map identity");
  core.onChanged("lio_recovery");
  check(core.state()["map_session_id"]==recovered_map_session,"same recovery callback is idempotent");
  check(core.query("before-recovery")["map_session_id"]==old_map_session&&
        core.query("before-recovery")["status"]=="cancelled","old receipt retains original map frame and cancellation");
  check(core.submit(single("after-recovery"))["map_session_id"]==recovered_map_session,
        "new command attaches new map identity without old identity becoming a motion gate");

  Queue yaw_queue;std::string error;
  Item optional{"optional",1,0,0,0,false};check(yaw_queue.setFinal(optional,error),"yaw-free point accepted");
  auto optional_generation=yaw_queue.generation();
  check(yaw_queue.appendFinal(Item{"oriented",2,0,0,1,true},error)&&
        yaw_queue.generation()==optional_generation&&!yaw_queue.active()->has_yaw,
        "append preserves optional yaw of old active point");
  check(!samePose(Item{"x",0,0,0,0,true},Item{"x",0,0,0,0,false}),"yaw requirement is part of active identity");
  check(samePose(Item{"x",0,0,0,1,false},Item{"x",0,0,0,2,false}),"irrelevant yaw does not alter yaw-free pose");
  Queue long_ids;CodexQueueCore long_core(long_ids,"long-session");
  const std::string managed_id(256,'r'),legacy_id(300,'g');
  check(long_core.manage(point(managed_id,"short-point"))["accepted"].asBool(),"managed receipt ID keeps the original 256 character limit");
  revision=long_ids.revision();
  check(!long_core.manage(point(managed_id+"r","another"))["accepted"].asBool()&&long_ids.revision()==revision,
        "managed ID above original limit is rejected without mutation");
  check(long_core.submit(single(legacy_id))["accepted"].asBool()&&long_core.query(legacy_id)["goal_id"]==legacy_id&&
        long_ids.finalGoal().id.size()<=128,"legacy submit keeps unrestricted receipt ID with bounded native point ID");
  check(long_core.cancel("alice",legacy_id,"long stop")["cancelled"].asBool(),"long legacy receipt retains precise cancellation scope");
  // Session lineage: previous-session coordinates are moved into this session,
  // unknown sessions are rejected, empty or current ones are used as-is.
  const auto near=[](double a,double b){return std::abs(a-b)<1e-9;};
  Queue lineage_queue;CodexQueueCore lineage_core(lineage_queue,"new-session");
  auto unknown=point("unknown-session","u");unknown["map_session_id"]="never-seen";
  check(!lineage_core.manage(unknown)["accepted"].asBool()&&lineage_core.query("unknown-session")["error"]=="map_session_unknown"&&
        !lineage_queue.hasFinal(),"unknown map session is rejected without mutation");
  lineage_core.setSessionLineage("old-session",Pose{3,4,kPi/2,1000,true},Pose{0,0,0,2000,true});
  auto moved=point("moved","m",2,"alice",3);moved["y"]=6;moved["map_session_id"]="old-session";moved["clear_intermediates"]=true;
  const auto moved_result=lineage_core.manage(moved);
  check(moved_result["accepted"].asBool()&&near(moved_result["x"].asDouble(),2)&&near(moved_result["y"].asDouble(),0)&&
        moved_result["coordinates_transformed_from"]=="old-session"&&near(lineage_queue.finalGoal().x,2),
        "previous-session point two metres ahead lands straight ahead in the new session");
  revision=lineage_queue.revision();
  check(lineage_core.manage(moved)["accepted"].asBool()&&lineage_queue.revision()==revision,"transformed request replays idempotently");
  auto current=point("current","c2",1,"alice",1);current["map_session_id"]="new-session";
  check(lineage_core.manage(current)["accepted"].asBool()&&near(lineage_core.query("current")["x"].asDouble(),1),
        "current session coordinates are used as-is");
  auto unknown_submit=single("unknown-submit");unknown_submit["map_session_id"]="never-seen";
  check(!lineage_core.submit(unknown_submit)["accepted"].asBool()&&lineage_queue.finalGoal().id=="m","submit also enforces the session gate");
  lineage_core.setPose(Pose{1,0,0,3000,true});
  const auto lineage_state=lineage_core.state();
  check(near(lineage_state["waypoint_queue"]["final_goal"]["relative"]["dx"].asDouble(),1)&&
        near(lineage_state["waypoint_queue"]["final_goal"]["relative"]["distance_m"].asDouble(),1)&&
        near(lineage_state["waypoint_queue"]["intermediates"][0]["relative"]["dx"].asDouble(),0)&&
        lineage_state["session_lineage"]["previous_session"]=="old-session",
        "relative offsets and lineage are reported in the state");

  // Receipts survive a restart: they follow the re-anchored points instead of
  // being taken for replacements, and keep their owner for cancellation.
  const auto exported=lineage_core.exportRecords();
  Queue restored_queue;CodexQueueCore restored_core(restored_queue,"restored-session");
  restored_core.setRestorePending(true);
  const auto held=restored_core.manage(point("while-pending","wp",1,"alice",1));
  check(!held["accepted"].asBool()&&held["error"]=="restore_pending"&&held["retry"].asBool()&&
        !restored_core.query("while-pending")["found"].asBool()&&restored_queue.intermediates().empty(),
        "point writes during a pending restore are refused without a receipt");
  check(!restored_core.submit(single("submit-pending"))["accepted"].asBool()&&!restored_core.query("submit-pending")["found"].asBool(),
        "submit during a pending restore is refused without a receipt");
  check(restored_core.state()["restore_pending"].asBool(),"state reports the pending restore");
  std::string restore_error;
  check(restored_queue.add(Item{"c2",5,5,0,0,false},restore_error)&&restored_queue.setFinal(Item{"m",7,1,0,0,false},restore_error,false),
        "re-anchored route rebuilt");
  restored_core.importRecords(exported,1,"new-session");restored_core.onChanged("restored_after_restart");
  check(restored_core.manage(point("while-pending","wp",1,"alice",1))["accepted"].asBool(),
        "the request refused during the pending restore is accepted afterwards under the same ID");
  check(restored_core.query("moved")["found"].asBool()&&restored_core.query("moved")["status"]=="queued"&&
        near(restored_core.query("moved")["x"].asDouble(),7)&&restored_core.query("moved")["restored_from_session"]=="new-session",
        "imported receipt follows the re-anchored point");
  check(restored_core.query("current")["status"]=="accepted","imported receipt of the active point executes again");
  check(restored_core.state()["restored"].asBool()&&restored_core.state()["restore_count"].asUInt64()==1&&
        !restored_core.state()["restore_pending"].asBool(),"state reports the restoration");
  check(restored_core.manage(current)["accepted"].asBool()&&restored_queue.revision()==restored_queue.revision(),
        "replaying an imported request returns its receipt");
  check(restored_core.cancel("alice","","stop")["cancelled"].asBool()&&!restored_queue.hasFinal(),
        "restored points keep their owner for cancellation");

  // Manual step receipts: bridge presence, one step at a time, bridge reports,
  // owner-scoped cancellation, takeover interruption and report timeouts.
  Queue step_queue;CodexQueueCore step_core(step_queue,"step-session");
  std::vector<std::string> published;bool last_cancel=false;int replans=0;Json::Value last_segments;
  step_core.setStepPublisher([&](const std::string &id,const Json::Value &segments,bool cancel){
    published.push_back(id);last_cancel=cancel;last_segments=segments;});
  step_core.setReplan([&]{++replans;});
  const auto segment=[](double ly,double duration,double lx=0,double rx=0){
    Json::Value value(Json::objectValue);value["lx"]=lx;value["ly"]=ly;value["rx"]=rx;value["duration_s"]=duration;return value;
  };
  const auto sequence=[](const std::string &id,const std::vector<Json::Value> &segments){
    Json::Value value(Json::objectValue);value["kind"]="manual_step";value["owner_id"]="alice";value["request_id"]=id;
    value["map_session_id"]="";value["segments"]=Json::Value(Json::arrayValue);
    for(const auto &item:segments)value["segments"].append(item);
    value["reason"]="test";return value;
  };
  const auto step=[&](const std::string &id,double ly=0.5,double duration=1.0,double lx=0){
    return sequence(id,{segment(ly,duration,lx)});
  };
  check(step_core.manualStep(step("step-1"),1000)["error"]=="sdk_bridge_unavailable","no bridge seen: step rejected");
  step_core.bridgeSeen(false,true,2000);
  check(step_core.manualStep(step("step-2"),2500)["error"]=="sdk_bridge_unavailable","bridge outside fusion mode rejects");
  step_core.bridgeSeen(true,false,3000);
  check(step_core.manualStep(step("step-3"),3500)["error"]=="sdk_not_ready","bridge not ready rejects");
  step_core.bridgeSeen(true,true,4000);
  check(step_core.manualStep(step("bad-axis",0.5,1.0,2.0),4500)["error"]=="invalid_direct_command","axis above one rejected");
  check(step_core.manualStep(step("bad-duration",0.5,0.05),4600)["error"]=="invalid_direct_command","total below 0.1 s rejected");
  check(step_core.manualStep(sequence("no-segments",{}),4601)["error"]=="invalid_direct_command","empty sequence rejected");
  check(step_core.manualStep(sequence("four-segments",{segment(0.5,1),segment(0.5,1),segment(0.5,1),segment(0.5,1)}),4602)
        ["error"]=="invalid_direct_command","more than three segments rejected");
  check(step_core.manualStep(sequence("short-segment",{segment(0.5,1),segment(0,0.04,0,0.5)}),4603)["error"]==
        "invalid_direct_command","a segment shorter than 0.05 s rejected");
  Json::Value missing_axis=segment(0.5,1);missing_axis.removeMember("rx");
  check(step_core.manualStep(sequence("missing-axis",{missing_axis}),4604)["error"]=="invalid_direct_command",
        "every segment names every axis");
  const auto accepted=step_core.manualStep(step("step-4"),5000);
  check(accepted["accepted"].asBool()&&accepted["status"]=="executing"&&published.size()==1&&published[0]=="step-4"&&!last_cancel,
        "step accepted and published once");
  check(step_core.manualStep(step("step-5"),5001)["error"]=="manual_step_active","second concurrent step rejected");
  check(step_core.manualStep(step("step-4"),5002)["status"]=="executing"&&published.size()==1,
        "replay returns the executing receipt without republishing");
  check(step_core.state()["manual_step"]["active"].asBool()&&step_core.state()["manual_step"]["request_id"]=="step-4",
        "state exposes the executing step");
  Json::Value report(Json::objectValue);report["request_id"]="step-4";report["active"]=true;report["remaining_s"]=0.4;
  step_core.manualStepState(report);
  check(step_core.query("step-4")["remaining_s"].asDouble()==0.4,"progress report updates remaining time");
  report["active"]=false;report["reason"]="duration_elapsed";
  step_core.manualStepState(report);
  check(step_core.query("step-4")["status"]=="finished"&&replans==1&&!step_core.state()["manual_step"]["active"].asBool(),
        "elapsed report finishes the step and requests one replan");
  step_core.manualStepState(report);
  check(replans==1,"repeated terminal report is ignored");
  check(step_core.manualStep(step("step-6"),6000)["accepted"].asBool(),"next step accepted after the previous finished");
  check(!step_core.cancel("bob","","other owner").isMember("manual_step_cancelled")&&step_core.query("step-6")["status"]=="executing",
        "another owner cannot cancel the step");
  check(step_core.cancel("alice","","stop")["manual_step_cancelled"].asBool()&&last_cancel&&published.back()=="step-6"&&
        step_core.query("step-6")["status"]=="cancelled"&&replans==2,"owner stop cancels the step and publishes the cancel");
  check(step_core.manualStep(step("step-7"),7000)["accepted"].asBool(),"step after cancel accepted");
  step_core.bridgeState(true,false,false);
  check(step_core.query("step-7")["status"]=="interrupted"&&step_core.query("step-7")["reason"]=="manual_takeover",
        "handheld takeover interrupts the step");
  check(step_core.manualStep(step("step-8"),7500)["error"]=="manual_takeover","latched takeover rejects new steps");
  step_core.bridgeState(false,false,false);
  check(step_core.manualStep(step("step-9"),8000)["accepted"].asBool(),"step accepted after release");
  step_core.tick(8000+1900000000LL);
  check(step_core.query("step-9")["status"]=="executing","within duration plus grace the step stays open");
  step_core.tick(8000+2000000001LL);
  check(step_core.query("step-9")["status"]=="interrupted"&&step_core.query("step-9")["reason"]=="bridge_no_report",
        "missing bridge report times out the step");
  step_core.bridgeSeen(true,true,9000);
  const auto chained=step_core.manualStep(sequence("chain",{segment(0,0.6,0,0.5),segment(0.6,2.0),segment(0,0.4,0,-0.5)}),9500);
  check(chained["accepted"].asBool()&&chained["segment_count"].asInt()==3&&chained["segment_index"].asInt()==0&&
        std::abs(chained["duration_s"].asDouble()-3.0)<1e-9&&last_segments.size()==3&&
        last_segments[1]["ly"].asDouble()==0.6&&last_segments[2]["rx"].asDouble()==-0.5,
        "a three-segment sequence is one receipt and one publication with every segment in order");
  Json::Value chain_report(Json::objectValue);chain_report["request_id"]="chain";chain_report["active"]=true;
  chain_report["remaining_s"]=1.5;chain_report["segment"]=1;step_core.manualStepState(chain_report);
  check(step_core.query("chain")["segment_index"].asInt()==1&&step_core.state()["manual_step"]["segment_index"].asInt()==1,
        "bridge reports the segment being executed");
  chain_report["active"]=false;chain_report["reason"]="duration_elapsed";step_core.manualStepState(chain_report);
  check(step_core.query("chain")["status"]=="finished","the sequence finishes once, after its last segment");
  check(step_core.manualStep(step("step-10"),10000000000LL)["error"]=="sdk_bridge_unavailable","stale bridge presence rejects");
  step_core.bridgeSeen(true,true,10000000000LL);
  check(step_core.manualStep(step("too-long",0.5,4000.0),10000000001LL)["error"]=="invalid_direct_command",
        "only the numeric sanity bound rejects a duration");
  check(step_core.manualStep(sequence("too-long-total",{segment(0.5,2000),segment(0.5,2000)}),10000000001LL)["error"]==
        "invalid_direct_command","the sanity bound applies to the whole sequence");
  check(step_core.manualStep(step("long-step",0.5,600.0),10000000002LL)["accepted"].asBool(),
        "the caller chooses the duration: a 600 s step is accepted");
  std::cout<<"codex_queue checks="<<checks<<"\n";
}
