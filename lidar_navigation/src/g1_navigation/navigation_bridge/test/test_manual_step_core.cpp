#include "navigation_bridge/manual_step_core.hpp"
#include <iostream>
#include <stdexcept>

using namespace navigation_bridge::manual;
namespace {
int checks=0;
void check(bool value,const char *description){++checks;if(!value)throw std::runtime_error(description);}
Json::Value segment(double ly,double duration,double lx=0,double rx=0) {
  Json::Value value(Json::objectValue);value["lx"]=lx;value["ly"]=ly;value["rx"]=rx;value["duration_s"]=duration;return value;
}
Json::Value step(const std::string &id,std::vector<Json::Value> segments,const std::string &owner="alice") {
  Json::Value value(Json::objectValue);value["owner_id"]=owner;value["request_id"]=id;value["reason"]="test";
  value["segments"]=Json::Value(Json::arrayValue);for(const auto &item:segments)value["segments"].append(item);
  return value;
}
Outlet live(){Outlet value;value.seen=value.fresh=value.ready=true;return value;}
constexpr std::int64_t kS=1000000000LL;
}

int main() {
  ManualStepCore core(100);
  check(core.barrierWallNs()==100,"a fresh control group fences restores older than its own start");
  Outlet missing;
  check(core.submit(step("no-sdk",{segment(.5,1)}),missing,0,200)["error"]=="sdk_bridge_unavailable",
        "no SDK status: refused");
  Outlet stale=live();stale.fresh=false;
  check(core.submit(step("stale",{segment(.5,1)}),stale,0,200)["error"]=="sdk_bridge_unavailable","stale SDK status: refused");
  Outlet held=live();held.takeover=true;
  check(core.submit(step("held",{segment(.5,1)}),held,0,200)["error"]=="manual_takeover","handheld takeover: refused");
  Outlet paused=live();paused.paused=true;
  check(core.submit(step("paused",{segment(.5,1)}),paused,0,200)["error"]=="paused","pause: refused");
  Outlet holding=live();holding.holding=true;
  check(core.submit(step("holding",{segment(.5,1)}),holding,0,200)["error"]=="controller_not_ready",
        "a held controller: refused");
  Outlet unready=live();unready.ready=false;
  check(core.submit(step("unready",{segment(.5,1)}),unready,0,200)["error"]=="sdk_not_ready","SDK not ready: refused");
  for(const auto &bad:{step("empty",{}),step("four",{segment(.5,1),segment(.5,1),segment(.5,1),segment(.5,1)}),
                       step("axis",{segment(1.5,1)}),step("short",{segment(.5,1),segment(0,.04,0,.5)}),
                       step("total",{segment(.5,.05)})})
    check(core.submit(bad,live(),0,200)["error"]=="invalid_direct_command","malformed segments: refused");
  check(!core.active(),"no rejected request starts a step");

  // Three segments run back to back; each tick returns the segment of that instant.
  auto accepted=core.submit(step("chain",{segment(0,.5,0,.6),segment(.7,2),segment(0,.5,-.4)}),live(),10*kS,1000);
  check(accepted["accepted"].asBool()&&accepted["status"]=="executing"&&accepted["segment_count"].asUInt()==3&&
        std::abs(accepted["duration_s"].asDouble()-3.0)<1e-9,"three-segment step accepted");
  check(core.barrierWallNs()==1000,"starting a direct move fences a queue restore");
  check(core.submit(step("other",{segment(.5,1)}),live(),10*kS,1001)["error"]=="manual_step_active","one step at a time");
  check(core.submit(step("chain",{segment(0,.5,0,.6),segment(.7,2),segment(0,.5,-.4)}),live(),10*kS,1002)["replayed"].asBool(),
        "identical retry replays the receipt");
  check(core.submit(step("chain",{segment(.3,1)}),live(),10*kS,1003)["error"]=="request_id_conflict",
        "same ID with other segments conflicts");
  auto axes=core.tick(live(),10*kS+kS/10,1100);
  check(axes&&axes->rx==0.6F&&axes->ly==0,"first segment");
  axes=core.tick(live(),10*kS+kS,1200);
  check(axes&&axes->ly==0.7F&&core.query("chain")["segment_index"].asUInt()==1,"second segment, reported");
  axes=core.tick(live(),10*kS+2.7*kS,1300);
  check(axes&&axes->lx==-0.4F,"third segment");
  check(core.barrierWallNs()==1300,"a running step keeps the restore fence current");
  std::string ended;
  check(!core.tick(live(),13*kS,1400,&ended)&&ended=="duration_elapsed","step ends after the last segment");
  check(core.query("chain")["status"]=="finished"&&core.query("chain")["ended_wall_ns"].asInt64()==1400,"finished receipt");
  check(!core.report()["active"].asBool()&&core.report()["request_id"]=="chain","report keeps the last step");

  // Takeover and pause interrupt a running step.
  check(core.submit(step("taken",{segment(.5,5)}),live(),20*kS,2000)["accepted"].asBool(),"next step accepted");
  ended.clear();
  check(!core.tick(held,20*kS+kS,2100,&ended)&&ended=="manual_takeover"&&core.query("taken")["status"]=="interrupted",
        "handheld takeover interrupts");
  check(core.submit(step("lost",{segment(.5,5)}),live(),30*kS,3000)["accepted"].asBool(),"step accepted");
  ended.clear();
  check(!core.tick(stale,30*kS+kS,3100,&ended)&&ended=="sdk_bridge_lost","losing the SDK status stops the step");
  check(core.submit(step("heldmid",{segment(.5,5)}),live(),35*kS,3500)["accepted"].asBool(),"step accepted");
  ended.clear();
  check(!core.tick(holding,35*kS+kS,3600,&ended)&&ended=="controller_not_ready"&&
        core.query("heldmid")["status"]=="interrupted","the controller leaving walking state stops the step");

  // Owner-scoped stop and fencing of a not yet received request.
  check(core.submit(step("mine",{segment(.5,5)}),live(),40*kS,4000)["accepted"].asBool(),"step accepted");
  auto other=core.cancel("bob","","stop",4100);
  check(!other["manual_step_cancelled"].asBool()&&core.active(),"another owner cannot stop the step");
  check(core.barrierWallNs()==4100,"any stop request fences a queue restore");
  auto mine=core.cancel("alice","","stop",4200);
  check(mine["manual_step_cancelled"].asBool()&&!core.active()&&core.query("mine")["status"]=="cancelled","owner stop");
  core.cancel("alice","late","fence",4300);
  auto late=core.submit(step("late",{segment(.5,1)}),live(),50*kS,5000);
  check(!late["accepted"].asBool()&&late["reason"]=="cancelled_before_acceptance"&&!core.active(),
        "a request cancelled before arrival never runs");
  check(!core.query("unknown")["found"].asBool(),"unknown query");
  core.noteBarrier(6000);
  check(core.barrierWallNs()==6000,"takeover or pause edges move the fence");
  std::cout<<"manual_step_core checks="<<checks<<"\n";
}
