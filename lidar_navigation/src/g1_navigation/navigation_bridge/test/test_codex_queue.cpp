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
  value["map_session_id"]="old-session-is-not-a-permit";value["control_epoch"]=999;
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
  check(core.manage(a)["accepted"].asBool(),"old session/epoch metadata does not gate accepted point");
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
  std::cout<<"codex_queue checks="<<checks<<"\n";
}
