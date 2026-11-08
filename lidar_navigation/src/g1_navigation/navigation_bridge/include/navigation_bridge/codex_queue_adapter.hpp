#pragma once

// Compatibility and receipts only. Queue remains the sole execution owner;
// this adapter never publishes a controller command or calculates a path.
#include "navigation_bridge/waypoint_queue.hpp"
#include "navigation_bridge/queue_store.hpp"
#include <jsoncpp/json/json.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <plan_interfaces/msg/navigation_queue_state.hpp>
#include <plan_interfaces/msg/manual_step.hpp>
#include <plan_interfaces/srv/submit_navigation_goal.hpp>
#include <plan_interfaces/srv/query_navigation_goal.hpp>
#include <plan_interfaces/srv/cancel_navigation_goal.hpp>
#include <plan_interfaces/srv/manage_fusion_waypoint_queue.hpp>
#include <plan_interfaces/srv/manual_step.hpp>
#include <functional>
#include <chrono>
#include <future>
#include <map>
#include <utility>

namespace navigation_bridge::waypoints {

// Longest manual step accepted, seconds. A numeric sanity bound only: the caller
// chooses the duration, and stopping early is the handheld's, the pause's or
// robot_stop's job.
constexpr double kManualStepMaxS=3600.0;
// Segments in one manual step: the tool layer plans at most this many amounts,
// and each must hold long enough to reach the controller.
constexpr unsigned kManualMaxSegments=3;
constexpr double kManualMinSegmentS=0.05;

inline std::string codexJson(const Json::Value &value) {
  Json::StreamWriterBuilder builder;builder["indentation"]="";
  return Json::writeString(builder,value);
}

// ROS-independent bookkeeping, exercised with the exact same Queue in tests.
class CodexQueueCore {
public:
  using Changed=std::function<void(const std::string&)>;
  // request_id, lx, ly, rx, duration_s, cancel
  // (request_id, segments [{lx,ly,rx,duration_s}], cancel)
  using StepPublisher=std::function<void(const std::string&,const Json::Value&,bool)>;
  CodexQueueCore(Queue &queue,std::string session,Changed changed={},std::function<void()> clear={})
    : queue_(queue),session_(std::move(session)),changed_(std::move(changed)),clear_(std::move(clear)) {}

  Json::Value submit(const Json::Value &request) {
    const std::string id=request["goal_id"].asString(),owner=request["owner_id"].asString();
    Json::Value duplicate;
    if(!begin(id,owner,request,duplicate))return duplicate;
    if(restore_pending_)return transient(id,owner,"restore_pending");
    if(blocked())return reject(id,request,barrier());
    const std::string point_id=id.size()<=128?id:compactPointId();
    Item point{point_id,request["x"].asDouble(),request["y"].asDouble(),0,
               request["has_yaw"].asBool()?request["yaw"].asDouble():0,request["has_yaw"].asBool()};
    if(!coordinates(request)||!valid(point))return reject(id,request,"invalid_goal");
    std::string transformed_from;
    if(!resolveSession(request,point,transformed_from))return reject(id,request,"map_session_unknown");
    std::string reason;
    if(!queue_.setFinal(point,reason,true))return reject(id,request,reason);
    remember(id,owner,point,request,transformed_from);
    finishChange("new_target");
    return query(id);
  }

  Json::Value manage(const Json::Value &request) {
    const std::string id=request["request_id"].asString(),owner=request["owner_id"].asString();
    Json::Value duplicate;
    if(!begin(id,owner,request,duplicate))return duplicate;
    const unsigned op=request["operation"].asUInt();
    const bool point_op=op==1||op==2||op==5;
    // The persisted route is still waiting for its anchor: edits would race the
    // re-anchoring. Transient, so the same request ID can be retried afterwards.
    if(point_op&&restore_pending_)return transient(id,owner,"restore_pending");
    if(point_op&&blocked())return reject(id,request,barrier());
    if(!request["before_id"].asString().empty()&&op!=1)
      return reject(id,request,"before_id_only_for_intermediate");
    Item point{request["waypoint_id"].asString(),request["x"].asDouble(),request["y"].asDouble(),0,
               request["has_yaw"].asBool()?request["yaw"].asDouble():0,request["has_yaw"].asBool()};
    if(point_op&&(!coordinates(request)||!valid(point)))return reject(id,request,"invalid_waypoint");
    std::string transformed_from;
    if(point_op&&!resolveSession(request,point,transformed_from))return reject(id,request,"map_session_unknown");
    std::string reason;bool accepted=false;
    switch(op) {
      case 1: accepted=queue_.add(point,reason,request["before_id"].asString());break;
      case 2: accepted=queue_.setFinal(point,reason,request["clear_intermediates"].asBool());break;
      case 5: accepted=queue_.appendFinal(point,reason);break;
      case 3: {
        std::vector<std::string> ids;
        for(const auto &value:request["ids"])ids.push_back(value.asString());
        if(ids.empty()||ids.size()>4)return reject(id,request,"unknown_or_duplicate_intermediate_id");
        for(const auto &item:ids) {
          if(std::none_of(queue_.intermediates().begin(),queue_.intermediates().end(),
              [&](const Item &p){return p.id==item;}))
            return reject(id,request,"unknown_or_duplicate_intermediate_id");
        }
        accepted=queue_.remove(ids,reason);break;
      }
      case 4: {
        auto ids=ownedIds(owner,"");
        if(ids.empty()){accepted=true;reason="no_owner_points";}
        else accepted=queue_.remove(ids,reason);
        break;
      }
      default:return reject(id,request,"unknown_operation");
    }
    if(!accepted)return reject(id,request,reason);
    if(point_op)remember(id,owner,point,request,transformed_from);
    else {
      Record record;record.request=request;record.result=base(id,owner);
      record.result["accepted"]=true;record.result["status"]="applied";record.result["reason"]=reason;
      records_[id]=std::move(record);
    }
    finishChange(reason);
    return query(id);
  }

  // Normalized segment list, or null when any segment is malformed.
  static Json::Value manualSegments(const Json::Value &segments,double &total) {
    total=0;
    if(!segments.isArray()||segments.empty()||segments.size()>kManualMaxSegments)return Json::nullValue;
    Json::Value out(Json::arrayValue);
    for(const auto &segment:segments) {
      if(!segment.isObject())return Json::nullValue;
      Json::Value clean(Json::objectValue);
      for(const char *key:{"lx","ly","rx","duration_s"}) {
        if(!segment[key].isNumeric()||!std::isfinite(segment[key].asDouble()))return Json::nullValue;
        clean[key]=segment[key].asDouble();
      }
      if(std::abs(clean["lx"].asDouble())>1||std::abs(clean["ly"].asDouble())>1||std::abs(clean["rx"].asDouble())>1||
         clean["duration_s"].asDouble()<kManualMinSegmentS)return Json::nullValue;
      total+=clean["duration_s"].asDouble();out.append(clean);
    }
    return total<0.1||total>kManualStepMaxS?Json::nullValue:out;
  }

  // Open-loop joystick sequence through the bridge. It is a receipt like any other
  // request: owner-scoped cancel, idempotent replay and query all apply.
  Json::Value manualStep(const Json::Value &request,std::int64_t now_ns) {
    const std::string id=request["request_id"].asString(),owner=request["owner_id"].asString();
    Json::Value duplicate;
    if(!begin(id,owner,request,duplicate))return duplicate;
    if(restore_pending_)return transient(id,owner,"restore_pending");
    if(blocked())return reject(id,request,barrier());
    if(!bridgeFresh(now_ns)||!bridge_fusion_)return reject(id,request,"sdk_bridge_unavailable");
    if(!bridge_ready_)return reject(id,request,"sdk_not_ready");
    if(!active_step_.empty())return reject(id,request,"manual_step_active");
    double duration=0;
    const Json::Value segments=manualSegments(request["segments"],duration);
    if(segments.isNull())return reject(id,request,"invalid_direct_command");
    Record record;record.request=request;record.result=base(id,owner);
    record.result["accepted"]=true;record.result["kind"]="manual_step";record.result["status"]="executing";
    record.result["segments"]=segments;record.result["segment_count"]=segments.size();
    record.result["segment_index"]=0;record.result["duration_s"]=duration;
    record.result["remaining_s"]=duration;record.result["reason"]=request["reason"].asString();
    record.result["map_session_id"]=mapSession();record.result["queue_active"]=queue_.active()!=nullptr;
    records_[id]=std::move(record);
    active_step_=id;step_deadline_ns_=now_ns+static_cast<std::int64_t>((duration+1.0)*1e9);
    if(step_)step_(id,segments,false);
    reason_="manual_step";
    return query(id);
  }

  Json::Value cancel(const std::string &owner,const std::string &id,const std::string &reason) {
    Json::Value result=base(id,owner);result["cancelled"]=false;
    if(owner.empty()){result["ok"]=false;result["error"]="invalid_owner";return result;}
    auto found=records_.find(id);
    if(!id.empty()&&found==records_.end()) {
      Record record;record.tombstone=true;record.result=base(id,owner);
      record.result["accepted"]=false;record.result["status"]="cancelled";
      record.result["reason"]="cancelled_before_acceptance";records_[id]=std::move(record);
      result["reason"]="cancelled_before_acceptance";
    }
    if(!active_step_.empty()&&(id.empty()||id==active_step_)&&
       records_.at(active_step_).result["owner_id"].asString()==owner) {
      endStep("cancelled",reason.empty()?"cancelled":reason,true);
      result["cancelled"]=true;result["manual_step_cancelled"]=true;
    }
    auto ids=ownedIds(owner,id);
    if(!ids.empty()) {
      std::string error;
      if(queue_.remove(ids,error)) {
        for(const auto &point_id:ids) {
          const auto binding=bindings_.find(point_id);
          if(binding!=bindings_.end()) {
            auto &record=records_.at(binding->second);
            if(!terminal(record.result["status"].asString())) {
              record.result["status"]="cancelled";record.result["reason"]=reason.empty()?"cancelled":reason;
            }
          }
        }
        result["cancelled"]=true;finishChange(reason.empty()?"cancelled":reason);
      } else {result["ok"]=false;result["error"]=error;}
    }
    result["waypoint_queue"]=queueState();
    return result;
  }

  Json::Value query(const std::string &id) const {
    const auto found=records_.find(id);
    if(found==records_.end()) {
      Json::Value result=base(id,"");result["found"]=false;return result;
    }
    auto result=found->second.result;
    const auto status=result["status"].asString();
    if(status=="cancelled"||status=="superseded"||status=="rejected")result["accepted"]=false;
    result["found"]=true;result["waypoint_queue"]=queueState();
    return result;
  }

  // The native entrypoints know whether they replaced a point. Do not infer
  // ownership from generation: adding an intermediate also changes generation
  // while retaining the previous final unchanged.
  void noteExternalReplacement(const std::vector<std::string> &ids) {
    for(const auto &id:ids) {
      auto binding=bindings_.find(id);
      if(binding==bindings_.end())continue;
      auto &record=records_.at(binding->second).result;
      if(!terminal(record["status"].asString())) {
        record["status"]="superseded";record["reason"]="external_goal_replaced";
      }
      if(last_active_request_==binding->second)last_active_request_.clear();
      bindings_.erase(binding);
    }
  }

  void onChanged(const std::string &reason) {
    const Item *active=queue_.active();
    if(reason=="lio_recovery"&&last_generation_!=queue_.generation())++map_epoch_;
    // Only the upstream Queue's matched progress callback uses goal_reached.
    // A deletion or replacement must never be reported as arrival.
    if(reason=="goal_reached"&&last_generation_!=queue_.generation()&&!last_active_request_.empty()) {
      auto it=records_.find(last_active_request_);
      if(it!=records_.end()&&!terminal(it->second.result["status"].asString())) {
        it->second.result["status"]="reached";it->second.result["reason"]="goal_reached";
      }
    }
    for(auto it=bindings_.begin();it!=bindings_.end();) {
      auto &record=records_.at(it->second);
      const Item *point=findPoint(it->first);
      const bool replaced=point&&!sameRecordPose(*point,record.result);
      if(!point||replaced) {
        if(!terminal(record.result["status"].asString())) {
          record.result["status"]=(replaced||reason=="new_target"||reason=="final_set")?"superseded":"cancelled";
          record.result["reason"]=reason;
        }
        it=bindings_.erase(it);continue;
      }
      if(!terminal(record.result["status"].asString())) {
        const bool executing=active&&active->id==it->first;
        if(executing) {
          const bool same_generation=record.result["generation"].isUInt64()&&
            record.result["generation"].asUInt64()==queue_.generation();
          if(!same_generation){record.result["progress"]=0.;record.result["status"]="accepted";}
          else if(record.result["status"]!="tracking")record.result["status"]="accepted";
          record.result["generation"]=Json::UInt64(queue_.generation());
        } else record.result["status"]="queued";
      }
      ++it;
    }
    last_active_request_.clear();
    if(active) {
      auto found=bindings_.find(active->id);
      if(found!=bindings_.end())last_active_request_=found->second;
    }
    last_generation_=queue_.generation();reason_=reason;
  }

  void bridgeState(bool manual_latched,bool remote_active,bool sdk_paused) {
    const bool was=manual_latched_||remote_active_||sdk_paused_;
    manual_latched_=manual_latched;remote_active_=remote_active;sdk_paused_=sdk_paused;
    if((manual_latched_||remote_active_||sdk_paused_)&&!was) {
      if(!active_step_.empty())endStep("interrupted",barrier(),false);
      clearQueue();finishChange(barrier());
    }
  }
  // Presence of the actuator-facing bridge (fusion mode) decides whether a manual
  // step can execute at all; --no-actuate launches have no bridge.
  void bridgeSeen(bool fusion_mode,bool ready,std::int64_t now_ns) {
    bridge_seen_ns_=now_ns;bridge_fusion_=fusion_mode;bridge_ready_=ready;
  }
  // Execution report from the bridge: {"request_id","active","remaining_s","segment","reason"}.
  void manualStepState(const Json::Value &report) {
    if(!report.isObject()||!report["request_id"].isString())return;
    const std::string id=report["request_id"].asString();
    if(id.empty()||id!=active_step_)return;
    auto &result=records_.at(id).result;
    if(report["active"].asBool()) {
      if(report["remaining_s"].isNumeric())result["remaining_s"]=report["remaining_s"].asDouble();
      if(report["segment"].isNumeric())result["segment_index"]=report["segment"].asInt();
      return;
    }
    const std::string reason=report["reason"].isString()?report["reason"].asString():"ended";
    const std::string status=reason=="duration_elapsed"?"finished":(reason=="cancelled"?"cancelled":"interrupted");
    endStep(status,reason,false);
  }
  // Bridge reports can be lost; an executing step must not stay open forever.
  void tick(std::int64_t now_ns) {
    if(!active_step_.empty()&&now_ns>=step_deadline_ns_)endStep("interrupted","bridge_no_report",false);
  }
  void setStepPublisher(StepPublisher publisher){step_=std::move(publisher);}
  // Called whenever an executing step ends; the queue decides whether to replan.
  void setReplan(std::function<void()> replan){replan_=std::move(replan);}

  void pause() {
    paused_=true;
    if(!active_step_.empty())endStep("interrupted","operator_pause",true);
    clearQueue();finishChange("operator_pause");
  }
  bool resume() {
    if(manual_latched_||remote_active_||sdk_paused_)return false;
    paused_=false;reason_="resumed";return true;
  }
  void confirmedResume() {
    // Called only after the existing SDK resume service acknowledges success.
    // Keep a remote-active observation until a new bridge message clears it.
    paused_=false;manual_latched_=false;sdk_paused_=false;reason_="resumed";
  }
  bool acceptsGoals() const {return !blocked();}

  void controllerState(const std::string &session,std::uint64_t generation,bool has_goal,
                       bool has_path,double progress,const std::string &reason) {
    if(session!=session_||generation!=queue_.generation()||!queue_.active()||
       !std::isfinite(progress)||progress<0)return;
    auto binding=bindings_.find(queue_.active()->id);
    if(binding==bindings_.end())return;
    auto &record=records_.at(binding->second).result;
    if(terminal(record["status"].asString()))return;
    record["progress"]=progress;record["controller_reason"]=reason;
    if(has_goal&&has_path)record["status"]="tracking";
    // Text such as goal_reached is diagnostic only. Arrival comes exclusively
    // from Queue::reached after its session/generation-matched progress event.
  }

  // Latest plausible robot pose; relative offsets in describe() derive from it.
  void setPose(const Pose &pose){pose_=pose;}
  const Pose &pose() const {return pose_;}

  // Coordinates sent for the previous map session are moved into this one with
  // the rigid transform between that session's last pose and this session's first.
  void setSessionLineage(std::string previous_session,const Pose &previous_pose,const Pose &anchor) {
    previous_session_=std::move(previous_session);previous_pose_=previous_pose;anchor_pose_=anchor;
    lineage_valid_=!previous_session_.empty()&&previous_pose.valid&&anchor.valid;
  }
  void setRestorePending(bool pending){restore_pending_=pending;}
  bool restorePending() const {return restore_pending_;}

  Json::Value exportRecords() const {
    Json::Value out(Json::objectValue);out["records"]=Json::Value(Json::objectValue);
    std::size_t kept=0;
    for(const auto &entry:records_) {
      const auto &result=entry.second.result;
      const bool bound=std::any_of(bindings_.begin(),bindings_.end(),[&](const auto &b){return b.second==entry.first;});
      if(!bound&&!entry.second.tombstone&&terminal(result["status"].asString())&&kept>=64)continue;
      Json::Value record(Json::objectValue);record["request"]=entry.second.request;record["result"]=result;
      record["tombstone"]=entry.second.tombstone;out["records"][entry.first]=record;++kept;
      if(kept>=256)break;
    }
    out["bindings"]=Json::Value(Json::objectValue);
    for(const auto &binding:bindings_)out["bindings"][binding.first]=binding.second;
    out["last_request"]=last_request_;out["last_active_request"]=last_active_request_;
    out["point_sequence"]=Json::UInt64(point_sequence_);
    return out;
  }
  // Restored points already carry their re-anchored coordinates; the receipts are
  // rewritten to match so onChanged() does not take them for replacements.
  void importRecords(const Json::Value &exported,std::uint64_t restore_count,const std::string &restored_from) {
    if(exported.isObject()&&exported["records"].isObject()) {
      for(const auto &id:exported["records"].getMemberNames()) {
        const auto &entry=exported["records"][id];
        if(!entry.isObject()||!entry["result"].isObject())continue;
        Record record;record.request=entry["request"];record.result=entry["result"];
        record.tombstone=entry["tombstone"].asBool();records_[id]=std::move(record);
      }
      if(exported["bindings"].isObject()) {
        for(const auto &point_id:exported["bindings"].getMemberNames()) {
          const std::string id=exported["bindings"][point_id].asString();
          const Item *point=findPoint(point_id);
          if(!point||!records_.count(id))continue;
          bindings_[point_id]=id;
          auto &result=records_.at(id).result;
          result["x"]=point->x;result["y"]=point->y;result["z"]=point->z;result["yaw"]=point->yaw;result["has_yaw"]=point->has_yaw;
          result["map_session_id"]=mapSession();result["restored_from_session"]=restored_from;
          result["restore_count"]=Json::UInt64(restore_count);result["generation"]=Json::nullValue;
        }
      }
      if(exported["last_request"].isString()&&records_.count(exported["last_request"].asString()))
        last_request_=exported["last_request"].asString();
      if(exported["point_sequence"].isUInt64())
        point_sequence_=std::max<std::uint64_t>(point_sequence_,static_cast<std::uint64_t>(exported["point_sequence"].asUInt64()));
    }
    restore_count_=restore_count;restored_from_=restored_from;restore_pending_=false;
  }
  std::uint64_t restoreCount() const {return restore_count_;}

  Json::Value state() const {
    Json::Value result(Json::objectValue);
    result["ok"]=true;result["protocol"]="jiarun_queue";
    result["map_session_id"]=mapSession();result["generation"]=Json::UInt64(queue_.generation());
    result["control_epoch"]=Json::UInt64(queue_.generation());result["ready"]=!blocked();
    result["manual_latched"]=manual_latched_;result["remote_active"]=remote_active_;
    result["sdk_paused"]=sdk_paused_;result["operator_paused"]=paused_;
    result["waypoint_queue"]=queueState();result["active_goal"]=Json::nullValue;
    result["pending_goal"]=Json::nullValue;result["owner_id"]=Json::nullValue;
    const Item *active=queue_.active();
    if(active) {
      auto binding=bindings_.find(active->id);
      if(binding!=bindings_.end()) {
        result["active_goal"]=records_.at(binding->second).result;
        result["owner_id"]=result["active_goal"]["owner_id"];
      }
    }
    result["status"]=blocked()?(paused_||sdk_paused_?"paused":"manual"):
      (result["active_goal"].isObject()?result["active_goal"]["status"].asString():(active?"accepted":"idle"));
    result["reason"]=blocked()?barrier():reason_;
    result["active_id"]=last_active_request_.empty()?Json::Value(Json::nullValue):Json::Value(last_active_request_);
    result["pending_id"]=Json::nullValue;
    result["last_goal"]=last_request_.empty()?Json::Value(Json::nullValue):records_.at(last_request_).result;
    result["manual_step"]=stepState();
    result["restored"]=restore_count_>0&&!restored_from_.empty();
    result["restore_pending"]=restore_pending_;
    result["restore_count"]=Json::UInt64(restore_count_);
    result["restored_from_session"]=restored_from_.empty()?Json::Value(Json::nullValue):Json::Value(restored_from_);
    if(lineage_valid_) {
      Json::Value lineage(Json::objectValue);lineage["previous_session"]=previous_session_;
      lineage["previous_pose"]=poseJson(previous_pose_);lineage["anchor_pose"]=poseJson(anchor_pose_);
      result["session_lineage"]=lineage;
    } else result["session_lineage"]=Json::nullValue;
    return result;
  }

private:
  struct Record {Json::Value request,result;bool tombstone{false};};
  static bool terminal(const std::string &status) {
    return status=="reached"||status=="cancelled"||status=="superseded"||status=="rejected"||status=="applied"||
      status=="finished"||status=="interrupted";
  }
  static Json::Value base(const std::string &id,const std::string &owner) {
    Json::Value result(Json::objectValue);result["ok"]=true;result["goal_id"]=id;
    result["request_id"]=id;result["owner_id"]=owner;return result;
  }
  static bool coordinates(const Json::Value &request) {
    return request["x"].isNumeric()&&request["y"].isNumeric()&&
      std::isfinite(request["x"].asDouble())&&std::isfinite(request["y"].asDouble())&&
      (!request["has_yaw"].asBool()||(request["yaw"].isNumeric()&&std::isfinite(request["yaw"].asDouble())));
  }
  static bool sameRecordPose(const Item &point,const Json::Value &record) {
    return samePose(point,Item{point.id,record["x"].asDouble(),record["y"].asDouble(),
      record["z"].asDouble(),record["yaw"].asDouble(),record["has_yaw"].asBool()});
  }
  // Empty or current session: as-is. Previous session: transformed. Anything
  // else was computed against a map this process cannot relate to.
  bool resolveSession(const Json::Value &request,Item &point,std::string &transformed_from) const {
    const std::string session=request["map_session_id"].isString()?request["map_session_id"].asString():"";
    if(session.empty()||session==session_||session==mapSession())return true;
    if(lineage_valid_&&session==previous_session_) {
      point=transformBetweenSessions(point,previous_pose_,anchor_pose_);transformed_from=previous_session_;return true;
    }
    return false;
  }
  bool bridgeFresh(std::int64_t now_ns) const {
    return bridge_seen_ns_>0&&now_ns>=bridge_seen_ns_&&now_ns-bridge_seen_ns_<=1000000000LL;
  }
  void endStep(const std::string &status,const std::string &reason,bool send_cancel) {
    if(active_step_.empty())return;
    auto &result=records_.at(active_step_).result;
    if(!terminal(result["status"].asString())){result["status"]=status;result["reason"]=reason;result["remaining_s"]=0.;}
    const std::string id=active_step_;active_step_.clear();last_step_=id;
    if(send_cancel&&step_)step_(id,Json::Value(Json::arrayValue),true);
    if(replan_)replan_();
  }
  Json::Value stepState() const {
    const std::string id=!active_step_.empty()?active_step_:last_step_;
    if(id.empty()||!records_.count(id))return Json::nullValue;
    const auto &result=records_.at(id).result;
    Json::Value out(Json::objectValue);
    for(const char *key:{"request_id","owner_id","status","reason","segments","segment_index","segment_count",
                         "duration_s","remaining_s","queue_active"})
      if(result.isMember(key))out[key]=result[key];
    out["active"]=!active_step_.empty();
    return out;
  }
  bool begin(const std::string &id,const std::string &owner,const Json::Value &request,Json::Value &answer) {
    if(id.empty()||(request.isMember("request_id")&&id.size()>256)||owner.empty()) {
      answer=base(id,owner);answer["ok"]=false;answer["accepted"]=false;answer["error"]="invalid_request_identity";return false;
    }
    const auto found=records_.find(id);
    if(found==records_.end())return true;
    if(found->second.tombstone&&found->second.result["owner_id"].asString()==owner) {
      answer=query(id);answer["error"]="cancelled_before_acceptance";return false;
    }
    if(found->second.request==request){answer=query(id);return false;}
    answer=base(id,owner);answer["ok"]=false;answer["accepted"]=false;
    answer["error"]="request_id_conflict";return false;
  }
  Json::Value reject(const std::string &id,const Json::Value &request,const std::string &reason) {
    Record record;record.request=request;record.result=base(id,request["owner_id"].asString());
    record.result["ok"]=false;record.result["accepted"]=false;record.result["status"]="rejected";
    record.result["error"]=reason;record.result["reason"]=reason;records_[id]=std::move(record);return query(id);
  }
  // A refusal that leaves no receipt: the condition is temporary and the same
  // request ID may be submitted again once it clears.
  Json::Value transient(const std::string &id,const std::string &owner,const std::string &reason) const {
    Json::Value result=base(id,owner);result["ok"]=false;result["accepted"]=false;result["found"]=false;
    result["status"]="rejected";result["error"]=reason;result["reason"]=reason;result["retry"]=true;
    result["waypoint_queue"]=queueState();return result;
  }
  void remember(const std::string &id,const std::string &owner,const Item &point,const Json::Value &request,
                const std::string &transformed_from="") {
    auto previous=bindings_.find(point.id);
    if(previous!=bindings_.end()&&previous->second!=id) {
      auto &old=records_.at(previous->second).result;
      if(!terminal(old["status"].asString())){old["status"]="superseded";old["reason"]="waypoint_replaced";}
    }
    Record record;record.request=request;record.result=base(id,owner);
    record.result["accepted"]=true;record.result["status"]="queued";
    record.result["waypoint_id"]=point.id;record.result["x"]=point.x;record.result["y"]=point.y;
    record.result["z"]=point.z;record.result["has_yaw"]=point.has_yaw;record.result["yaw"]=point.yaw;
    record.result["map_session_id"]=mapSession();record.result["control_epoch"]=Json::UInt64(queue_.generation());
    record.result["generation"]=Json::nullValue;record.result["reason"]=request["reason"].asString();
    record.result["progress"]=0.;
    if(!transformed_from.empty())record.result["coordinates_transformed_from"]=transformed_from;
    records_[id]=std::move(record);bindings_[point.id]=id;last_request_=id;
  }
  const Item *findPoint(const std::string &id) const {
    for(const auto &point:queue_.intermediates())if(point.id==id)return &point;
    if(queue_.hasFinal()&&queue_.finalGoal().id==id)return &queue_.finalGoal();
    return nullptr;
  }
  std::string compactPointId() {
    std::string id;
    do{id="codex_single_"+std::to_string(++point_sequence_);}while(findPoint(id)||bindings_.count(id));
    return id;
  }
  std::vector<std::string> ownedIds(const std::string &owner,const std::string &request) const {
    std::vector<std::string> result;
    for(const auto &binding:bindings_) {
      const auto &record=records_.at(binding.second);
      if(findPoint(binding.first)&&record.result["owner_id"].asString()==owner&&
         (request.empty()||binding.second==request))result.push_back(binding.first);
    }
    return result;
  }
  Json::Value describe(const Item &point) const {
    Json::Value result(Json::objectValue);result["waypoint_id"]=point.id;result["id"]=point.id;
    result["x"]=point.x;result["y"]=point.y;result["z"]=point.z;
    result["has_yaw"]=point.has_yaw;result["yaw"]=point.yaw;
    auto found=bindings_.find(point.id);
    if(found!=bindings_.end()) {
      const auto &record=records_.at(found->second).result;
      result["goal_id"]=found->second;result["owner_id"]=record["owner_id"];
      result["status"]=record["status"];result["generation"]=record["generation"];
    } else {result["goal_id"]=Json::nullValue;result["owner_id"]=Json::nullValue;result["status"]="external";}
    result["relative"]=pose_.valid?relativeJson(relative(pose_,point)):Json::Value(Json::nullValue);
    return result;
  }
  Json::Value queueState() const {
    Json::Value result(Json::objectValue);result["revision"]=Json::UInt64(queue_.revision());
    result["intermediates"]=Json::Value(Json::arrayValue);
    for(const auto &point:queue_.intermediates())result["intermediates"].append(describe(point));
    result["has_final"]=queue_.hasFinal();result["completed"]=queue_.completed();
    result["final_goal"]=queue_.hasFinal()?describe(queue_.finalGoal()):Json::Value(Json::nullValue);
    const auto active=queue_.active();result["active_id"]=active?Json::Value(active->id):Json::Value(Json::nullValue);
    const auto found=active?bindings_.find(active->id):bindings_.end();
    result["active_goal_id"]=found==bindings_.end()?Json::Value(Json::nullValue):Json::Value(found->second);
    result["relative_pose_stamp_ns"]=pose_.valid?Json::Value(Json::Int64(pose_.stamp_ns)):Json::Value(Json::nullValue);
    return result;
  }
  bool blocked() const {return paused_||manual_latched_||remote_active_||sdk_paused_;}
  std::string mapSession() const {return map_epoch_?session_+":map:"+std::to_string(map_epoch_):session_;}
  std::string barrier() const {return paused_?"operator_pause":(sdk_paused_?"sdk_paused":"manual_takeover");}
  void clearQueue(){if(clear_)clear_();else queue_.clear();}
  void finishChange(const std::string &reason){onChanged(reason);if(changed_)changed_(reason);}
  Queue &queue_;std::string session_;Changed changed_;std::function<void()> clear_;
  StepPublisher step_;std::function<void()> replan_;
  std::map<std::string,Record> records_;std::map<std::string,std::string> bindings_;
  std::string last_active_request_,last_request_,reason_{"ready"};std::uint64_t last_generation_{},map_epoch_{},point_sequence_{};
  bool manual_latched_{false},remote_active_{false},sdk_paused_{false},paused_{false};
  std::string active_step_,last_step_;std::int64_t step_deadline_ns_{};
  std::int64_t bridge_seen_ns_{};bool bridge_fusion_{false},bridge_ready_{false};
  Pose pose_,previous_pose_,anchor_pose_;std::string previous_session_,restored_from_;
  bool lineage_valid_{false},restore_pending_{false};std::uint64_t restore_count_{};
};

class CodexQueueAdapter {
public:
  using State=plan_interfaces::msg::NavigationQueueState;
  CodexQueueAdapter(rclcpp::Node &node,Queue &queue,std::string frame,std::string session,
      CodexQueueCore::Changed changed,std::function<State()> state,std::function<void()> clear)
    : node_(node),frame_(std::move(frame)),state_(std::move(state)),core_(queue,std::move(session),std::move(changed),std::move(clear)),session_(core_.state()["map_session_id"].asString()) {
    publisher_=node_.create_publisher<std_msgs::msg::String>("/g1/navigation/adapter_state",rclcpp::QoS(1).reliable().transient_local());
    step_publisher_=node_.create_publisher<plan_interfaces::msg::ManualStep>("/g1/navigation/manual_step",rclcpp::QoS(1).reliable());
    core_.setStepPublisher([this](const std::string &id,const Json::Value &segments,bool cancel){
      plan_interfaces::msg::ManualStep message;message.header.stamp=node_.now();message.header.frame_id=frame_;
      message.session_id=session_;message.request_id=id;message.cancel=cancel;
      for(const auto &segment:segments) {
        plan_interfaces::msg::ManualSegment item;item.lx=segment["lx"].asDouble();item.ly=segment["ly"].asDouble();
        item.rx=segment["rx"].asDouble();item.duration_s=segment["duration_s"].asDouble();
        message.segments.push_back(item);
      }
      step_publisher_->publish(message);
    });
    submit_=node_.create_service<Submit>("/g1/navigation/submit",[this](const std::shared_ptr<Submit::Request> request,std::shared_ptr<Submit::Response> response){
      auto body=pointRequest(*request);body["goal_id"]=request->goal_id;body["kind"]="submit";
      auto result=core_.submit(body);response->accepted=result["accepted"].asBool();response->result_json=codexJson(result);publish();
    });
    query_=node_.create_service<Query>("/g1/navigation/query",[this](const std::shared_ptr<Query::Request> request,std::shared_ptr<Query::Response> response){
      response->result_json=codexJson(core_.query(request->goal_id));
    });
    cancel_=node_.create_service<Cancel>("/g1/navigation/cancel",[this](const std::shared_ptr<Cancel::Request> request,std::shared_ptr<Cancel::Response> response){
      auto result=core_.cancel(request->owner_id,request->goal_id,request->reason);
      response->cancelled=result["cancelled"].asBool();response->result_json=codexJson(result);publish();
    });
    const auto manage=[this](const std::shared_ptr<Manage::Request> request,std::shared_ptr<Manage::Response> response){
      auto body=pointRequest(*request);body["kind"]="manage";body["request_id"]=request->request_id;
      body["operation"]=request->operation;body["clear_intermediates"]=request->clear_intermediates;
      body["waypoint_id"]=request->waypoint_id;body["before_id"]=request->before_id;
      body["ids"]=Json::Value(Json::arrayValue);for(const auto &id:request->ids)body["ids"].append(id);
      auto result=core_.manage(body);response->accepted=result["accepted"].asBool();response->result_json=codexJson(result);publish();
    };
    manage_=node_.create_service<Manage>("/g1/navigation/manage_queue",manage);
    manage_v2_=node_.create_service<Manage>("/g1/navigation/manage_queue_v2",manage);
    manual_step_=node_.create_service<Step>("/g1/navigation/manual_step",[this](const std::shared_ptr<Step::Request> request,std::shared_ptr<Step::Response> response){
      Json::Value body(Json::objectValue);body["kind"]="manual_step";body["owner_id"]=request->owner_id;
      body["request_id"]=request->request_id;body["map_session_id"]=request->map_session_id;
      body["segments"]=Json::Value(Json::arrayValue);
      for(const auto &segment:request->segments) {
        Json::Value item(Json::objectValue);item["lx"]=segment.lx;item["ly"]=segment.ly;item["rx"]=segment.rx;
        item["duration_s"]=segment.duration_s;body["segments"].append(item);
      }
      body["reason"]=request->reason;
      auto result=core_.manualStep(body,steadyNs());response->accepted=result["accepted"].asBool();
      response->result_json=codexJson(result);publish();
    });
    bridge_=node_.create_subscription<std_msgs::msg::String>("/g1/navigation/bridge_state",10,
      [this](std_msgs::msg::String::ConstSharedPtr message){
        Json::CharReaderBuilder builder;Json::Value value;std::string error;
        std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
        if(!reader->parse(message->data.data(),message->data.data()+message->data.size(),&value,&error)||!value.isObject()||
           !value["manual_latched"].isBool()||!value["remote_active"].isBool()||!value["sdk_paused"].isBool())return;
        // reason/freshness strings are historical diagnostics, never a latch.
        core_.bridgeSeen(value["fusion_mode"].asBool(),value["ready"].asBool(),steadyNs());
        core_.bridgeState(value["manual_latched"].asBool(),value["remote_active"].asBool(),value["sdk_paused"].asBool());
        if(value["manual_step"].isObject())core_.manualStepState(value["manual_step"]);
        publish();
      });
    controller_=node_.create_subscription<std_msgs::msg::String>("/g1/controller/status",10,
      [this](std_msgs::msg::String::ConstSharedPtr message){
        Json::CharReaderBuilder builder;Json::Value value;std::string error;
        std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
        if(!reader->parse(message->data.data(),message->data.data()+message->data.size(),&value,&error)||
           !value.isObject()||!value["session_id"].isString()||!value["generation"].isUInt64()||
           !value["has_goal"].isBool()||!value["has_path"].isBool())return;
        const auto &progress=value.isMember("progress_m")?value["progress_m"]:value["progress"];
        if(!progress.isNumeric())return;
        core_.controllerState(value["session_id"].asString(),value["generation"].asUInt64(),
          value["has_goal"].asBool(),value["has_path"].asBool(),progress.asDouble(),
          value["reason"].isString()?value["reason"].asString():"");
      });
    pause_=node_.create_service<std_srvs::srv::Trigger>("/g1/navigation/pause",[this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response){
      core_.pause();response->success=true;response->message="paused";publish();
    });
    resume_group_=node_.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    resume_client_=node_.create_client<std_srvs::srv::Trigger>("/g1/navigation/bridge_resume",rmw_qos_profile_services_default,resume_group_);
    resume_=node_.create_service<std_srvs::srv::Trigger>("/g1/navigation/resume",[this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response){
      response->success=false;
      if(!resume_client_->service_is_ready()){response->message="SDK bridge resume service unavailable";return;}
      try {
        auto future=resume_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        if(future.wait_for(std::chrono::seconds(2))!=std::future_status::ready) {
          response->message="SDK resume outcome unknown; local pause retained";return;
        }
        const auto sdk=future.get();response->success=sdk->success;response->message=sdk->message;
        if(sdk->success){core_.confirmedResume();publish();}
      }catch(const std::exception &error){response->message=std::string("SDK resume failed: ")+error.what();}
    });
    timer_=node_.create_wall_timer(std::chrono::milliseconds(200),[this]{core_.tick(steadyNs());publish();});
    onChanged();
  }
  void onChanged(){core_.onChanged(state_().reason);publish();}
  bool acceptsGoals() const {return core_.acceptsGoals();}
  void noteExternalReplacement(const std::vector<std::string> &ids){core_.noteExternalReplacement(ids);publish();}
  void setPose(const Pose &pose){core_.setPose(pose);}
  void setReplan(std::function<void()> replan){core_.setReplan(std::move(replan));}
  void setSessionLineage(const std::string &previous,const Pose &previous_pose,const Pose &anchor){core_.setSessionLineage(previous,previous_pose,anchor);}
  void setRestorePending(bool pending){core_.setRestorePending(pending);publish();}
  Json::Value exportRecords() const {return core_.exportRecords();}
  void importRecords(const Json::Value &exported,std::uint64_t restore_count,const std::string &restored_from){core_.importRecords(exported,restore_count,restored_from);}
  std::uint64_t restoreCount() const {return core_.restoreCount();}
private:
  using Submit=plan_interfaces::srv::SubmitNavigationGoal;
  using Query=plan_interfaces::srv::QueryNavigationGoal;
  using Cancel=plan_interfaces::srv::CancelNavigationGoal;
  using Manage=plan_interfaces::srv::ManageFusionWaypointQueue;
  using Step=plan_interfaces::srv::ManualStep;
  static std::int64_t steadyNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  template<class Request> static Json::Value pointRequest(const Request &request) {
    Json::Value body(Json::objectValue);body["owner_id"]=request.owner_id;
    body["map_session_id"]=request.map_session_id;body["control_epoch"]=Json::UInt64(request.control_epoch);
    body["x"]=request.x;body["y"]=request.y;body["has_yaw"]=request.has_yaw;body["yaw"]=request.yaw;body["reason"]=request.reason;return body;
  }
  void publish(){std_msgs::msg::String message;auto value=core_.state();value["frame_id"]=frame_;value["adapter_stamp_ns"]=Json::Int64(node_.now().nanoseconds());message.data=codexJson(value);publisher_->publish(message);}
  rclcpp::Node &node_;std::string frame_;std::function<State()> state_;CodexQueueCore core_;std::string session_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::Publisher<plan_interfaces::msg::ManualStep>::SharedPtr step_publisher_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr bridge_,controller_;
  rclcpp::Service<Submit>::SharedPtr submit_;rclcpp::Service<Query>::SharedPtr query_;
  rclcpp::Service<Cancel>::SharedPtr cancel_;rclcpp::Service<Manage>::SharedPtr manage_,manage_v2_;
  rclcpp::Service<Step>::SharedPtr manual_step_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_,resume_;
  rclcpp::CallbackGroup::SharedPtr resume_group_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr resume_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace navigation_bridge::waypoints
