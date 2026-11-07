#include "navigation_bridge/queue_store.hpp"
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unistd.h>

using namespace navigation_bridge::waypoints;
namespace {
int checks=0;
void check(bool value,const char *text){++checks;if(!value)throw std::runtime_error(text);}
bool near(double a,double b,double tolerance=1e-9){return std::abs(a-b)<=tolerance;}
bool sameItem(const Item &a,const Item &b){
  return a.id==b.id&&near(a.x,b.x,1e-9)&&near(a.y,b.y,1e-9)&&a.has_yaw==b.has_yaw&&
    (!a.has_yaw||near(std::remainder(a.yaw-b.yaw,2*kPi),0,1e-9));
}
}

int main(){
  // Relative offsets are body-frame: +x forward, +y left of the pose heading.
  const Pose east{3,4,kPi/2,1000,true};
  const Item ahead{"ahead",3,6,0,0,false};
  const auto rel=relative(east,ahead);
  check(near(rel.dx,2)&&near(rel.dy,0,1e-12)&&near(rel.distance,2),"point two metres ahead of a north-facing robot");
  const Item left{"left",1,4,0,kPi,true};
  const auto rel_left=relative(east,left);
  check(near(rel_left.dx,0,1e-12)&&near(rel_left.dy,2)&&near(rel_left.dyaw,kPi/2),"point two metres left keeps relative yaw");

  // Re-anchoring at the new session origin reproduces the same body-frame offset.
  const Pose origin{0,0,0,2000,true};
  const auto moved=reanchor(ahead,rel,origin);
  check(near(moved.x,2)&&near(moved.y,0,1e-12)&&moved.id=="ahead","re-anchored at origin lies straight ahead");
  const auto moved_left=reanchor(left,rel_left,origin);
  check(near(moved_left.x,0,1e-12)&&near(moved_left.y,2)&&near(moved_left.yaw,kPi/2),"re-anchored yaw follows the anchor");

  // Round trip for an arbitrary pose and anchor; yaw wraps.
  const Pose pose{1.5,-2.25,2.9,3000,true};
  const Item point{"p",4.2,-1.1,0,-3.0,true};
  check(sameItem(reanchor(point,relative(pose,point),pose),point),"relative then reanchor at the same pose is identity");
  const Pose anchor{-7,3,-1.2,4000,true};
  const auto there=reanchor(point,relative(pose,point),anchor);
  check(near(relative(anchor,there).dx,relative(pose,point).dx)&&near(relative(anchor,there).dy,relative(pose,point).dy)&&
        near(std::remainder(relative(anchor,there).dyaw-relative(pose,point).dyaw,2*kPi),0),
        "body-frame offset is preserved under a change of anchor");
  check(sameItem(transformBetweenSessions(point,pose,pose),point),"same pose in both sessions is identity");
  check(sameItem(transformBetweenSessions(point,pose,anchor),there),"session transform equals relative/reanchor");

  // Plausibility: time must advance and speed must stay bounded.
  Pose previous{0,0,0,1000000000,true};
  check(plausible(Pose{},Pose{5,5,0,1,true},1.5),"first pose after an invalid one is accepted");
  check(!plausible(previous,Pose{0.1,0,0,1000000000,true},1.5),"repeated stamp rejected");
  check(!plausible(previous,Pose{0.1,0,0,900000000,true},1.5),"stamp going backwards rejected");
  check(plausible(previous,Pose{0.14,0,0,1100000000,true},1.5),"0.14 m in 0.1 s is within 1.5 m/s");
  check(!plausible(previous,Pose{0.5,0,0,1100000000,true},1.5),"0.5 m in 0.1 s exceeds 1.5 m/s plus slack");
  check(!plausible(previous,Pose{std::nan(""),0,0,1100000000,true},1.5),"non-finite rejected");

  // Snapshot freshness.
  Snapshot snapshot;snapshot.saved_wall_ns=100000000000LL;
  check(fresh(snapshot,120000000000LL,30),"20 s old is fresh within 30 s");
  check(!fresh(snapshot,131000000000LL,30),"31 s old is stale");
  check(!fresh(snapshot,90000000000LL,30),"saved in the future is not fresh");
  check(!fresh(Snapshot{},1,30),"unsaved snapshot is not fresh");
  check(!snapshot.hasPending(),"empty snapshot has nothing pending");
  snapshot.intermediates.push_back({Item{"a",1,0,0,0,false},Relative{}});
  check(snapshot.hasPending(),"staged intermediate counts as pending");
  snapshot.intermediates.clear();snapshot.final=StoredItem{Item{"f",2,0,0,0,false},Relative{}};snapshot.completed=true;
  check(!snapshot.hasPending(),"completed final is not pending");
  snapshot.completed=false;check(snapshot.hasPending(),"unfinished final is pending");

  // JSON round trip and atomic file replacement.
  snapshot.session="s1";snapshot.previous_session="s0";snapshot.restore_count=2;snapshot.last_pose=pose;
  snapshot.intermediates.push_back({Item{"a",1,2,0,0.5,true},relative(pose,Item{"a",1,2,0,0.5,true})});
  snapshot.records["records"]=Json::Value(Json::objectValue);snapshot.records["records"]["r1"]["result"]["status"]="queued";
  Snapshot parsed;
  check(fromJson(toJson(snapshot),parsed),"snapshot JSON parses");
  check(parsed.session=="s1"&&parsed.previous_session=="s0"&&parsed.restore_count==2&&parsed.last_pose.valid&&
        near(parsed.last_pose.yaw,pose.yaw)&&parsed.intermediates.size()==1&&parsed.final&&parsed.final->item.id=="f"&&
        parsed.records["records"]["r1"]["result"]["status"]=="queued","snapshot fields survive the round trip");
  check(near(parsed.intermediates[0].rel.dx,snapshot.intermediates[0].rel.dx)&&
        near(parsed.intermediates[0].rel.dyaw,snapshot.intermediates[0].rel.dyaw),"relative offsets survive the round trip");
  Json::Value bad=toJson(snapshot);bad["version"]=2;
  check(!fromJson(bad,parsed),"unknown version rejected");
  bad=toJson(snapshot);for(int i=0;i<5;++i)bad["intermediates"].append(bad["intermediates"][0]);
  check(!fromJson(bad,parsed),"more than four intermediates rejected");
  bad=toJson(snapshot);bad["last_pose"]["x"]="nope";
  check(!fromJson(bad,parsed),"invalid pose rejected");

  const std::string directory="/tmp/queue_store_test_"+std::to_string(::getpid());
  const std::string path=directory+"/goal_queue.json";
  check(!readSnapshot(path),"missing file reads as nothing");
  check(writeSnapshot(path,snapshot),"write creates the directory and the file");
  check(::access((path+".tmp").c_str(),F_OK)!=0,"temporary file is renamed away");
  auto read=readSnapshot(path);
  check(read&&read->session=="s1"&&read->intermediates.size()==1&&read->final,"written snapshot reads back");
  {std::ofstream corrupt(path);corrupt<<"{not json";}
  check(!readSnapshot(path),"corrupt file reads as nothing");
  check(writeSnapshot(path,snapshot)&&readSnapshot(path),"rewrite replaces the corrupt file");
  removeSnapshot(path);
  check(!readSnapshot(path),"removed file reads as nothing");
  check(!writeSnapshot("",snapshot),"empty path disables persistence");
  ::rmdir(directory.c_str());
  std::cout<<"queue store checks passed: "<<checks<<std::endl;
  return 0;
}
