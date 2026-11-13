#pragma once
// Direct-move receipts and timing owned by the actuator bridge, outside the lidar
// group. A step is a sequence of constant joystick segments held back to back;
// it ends with a neutral output. Nothing here knows about maps or the queue, so
// direct moves keep working while localization and planning restart.
#include <json/json.h>

#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace navigation_bridge::manual {

// Segments per step: the tool layer plans at most this many amounts, and each
// must hold long enough to reach the controller.
constexpr unsigned kMaxSegments=3;
constexpr double kMinSegmentS=0.05;
// Longest step accepted, seconds. A numeric sanity bound only.
constexpr double kMaxStepS=3600.0;
constexpr std::size_t kMaxRecords=1024;

struct Outlet {
  bool seen{false};      // SDK status ever received
  bool fresh{false};     // SDK status received recently
  bool ready{false};     // SDK gate ready to publish
  bool takeover{false};  // handheld latched or active
  bool paused{false};    // SDK pause or explicit operator pause
  bool holding{false};   // the selected controller cannot take commands yet
};

struct Axes {float lx{0},ly{0},rx{0};};

inline std::string compactJson(const Json::Value &value) {
  Json::StreamWriterBuilder builder;builder["indentation"]="";
  return Json::writeString(builder,value);
}

class ManualStepCore {
public:
  explicit ManualStepCore(std::int64_t started_wall_ns) : barrier_wall_ns_(started_wall_ns) {}

  // Normalized segment list, or null when any segment is malformed.
  static Json::Value segments(const Json::Value &input,double &total) {
    total=0;
    if(!input.isArray()||input.empty()||input.size()>kMaxSegments)return Json::nullValue;
    Json::Value out(Json::arrayValue);
    for(const auto &segment:input) {
      if(!segment.isObject())return Json::nullValue;
      Json::Value clean(Json::objectValue);
      for(const char *key:{"lx","ly","rx","duration_s"}) {
        if(!segment[key].isNumeric()||!std::isfinite(segment[key].asDouble()))return Json::nullValue;
        clean[key]=segment[key].asDouble();
      }
      if(std::abs(clean["lx"].asDouble())>1||std::abs(clean["ly"].asDouble())>1||std::abs(clean["rx"].asDouble())>1||
         clean["duration_s"].asDouble()<kMinSegmentS)return Json::nullValue;
      total+=clean["duration_s"].asDouble();out.append(clean);
    }
    return total<0.1||total>kMaxStepS?Json::nullValue:out;
  }

  // request: owner_id, request_id, segments, reason.
  Json::Value submit(const Json::Value &request,const Outlet &outlet,std::int64_t now_ns,std::int64_t wall_ns) {
    const std::string id=request["request_id"].asString(),owner=request["owner_id"].asString();
    if(id.empty()||owner.empty())return failure(id,owner,"invalid_request_identity");
    const std::string signature=compactJson(identity(request));
    auto found=records_.find(id);
    if(found!=records_.end()) {
      if(found->second.tombstone)return found->second.result;
      if(found->second.owner!=owner||found->second.signature!=signature)
        return failure(id,owner,"request_id_conflict");
      Json::Value replay=query(id);replay["replayed"]=true;return replay;
    }
    double total=0;
    const Json::Value parsed=segments(request["segments"],total);
    std::string error;
    if(!outlet.seen||!outlet.fresh)error="sdk_bridge_unavailable";
    else if(outlet.takeover)error="manual_takeover";
    else if(outlet.paused)error="paused";
    else if(outlet.holding)error="controller_not_ready";
    else if(!outlet.ready)error="sdk_not_ready";
    else if(!active_.empty())error="manual_step_active";
    else if(parsed.isNull())error="invalid_direct_command";
    Record record;record.owner=owner;record.signature=signature;record.result=base(id,owner);
    record.result["reason"]=request["reason"].asString();
    if(!error.empty()) {
      record.result["accepted"]=false;record.result["status"]="rejected";record.result["error"]=error;
      record.result["ok"]=false;
      store(id,std::move(record));
      return records_.at(id).result;
    }
    record.result["accepted"]=true;record.result["status"]="executing";record.result["segments"]=parsed;
    record.result["segment_count"]=parsed.size();record.result["segment_index"]=0;
    record.result["duration_s"]=total;record.result["remaining_s"]=total;
    record.result["started_wall_ns"]=Json::Int64(wall_ns);
    record.started_ns=now_ns;
    double offset=0;
    for(const auto &segment:parsed) {
      offset+=segment["duration_s"].asDouble();
      record.plan.push_back({{static_cast<float>(segment["lx"].asDouble()),static_cast<float>(segment["ly"].asDouble()),
                              static_cast<float>(segment["rx"].asDouble())},static_cast<std::int64_t>(offset*1e9)});
    }
    store(id,std::move(record));
    active_=id;barrier_wall_ns_=wall_ns;
    return records_.at(id).result;
  }

  // Axes to send now, or nullopt when no step runs. An ending step reports its
  // reason through ended so the caller sends one neutral packet.
  std::optional<Axes> tick(const Outlet &outlet,std::int64_t now_ns,std::int64_t wall_ns,std::string *ended=nullptr) {
    if(active_.empty())return std::nullopt;
    auto &record=records_.at(active_);
    barrier_wall_ns_=wall_ns;
    const auto elapsed=now_ns-record.started_ns;
    std::string reason;
    if(outlet.takeover)reason="manual_takeover";
    else if(outlet.paused)reason="paused";
    else if(outlet.holding)reason="controller_not_ready";
    else if(!outlet.fresh)reason="sdk_bridge_lost";
    else if(elapsed>=record.plan.back().end_offset_ns)reason="duration_elapsed";
    if(!reason.empty()) {
      finish(reason=="duration_elapsed"?"finished":"interrupted",reason,wall_ns);
      if(ended)*ended=reason;
      return std::nullopt;
    }
    std::size_t index=0;
    while(index+1<record.plan.size()&&elapsed>=record.plan[index].end_offset_ns)++index;
    record.result["segment_index"]=static_cast<Json::UInt>(index);
    record.result["remaining_s"]=std::max(0.0,(record.plan.back().end_offset_ns-elapsed)*1e-9);
    return record.plan[index].axes;
  }

  // Owner-scoped stop. An explicit unknown ID is fenced so a late arrival never runs.
  Json::Value cancel(const std::string &owner,const std::string &id,const std::string &reason,std::int64_t wall_ns) {
    Json::Value result(Json::objectValue);result["ok"]=!owner.empty();result["cancelled"]=false;
    result["manual_step_cancelled"]=false;result["owner_id"]=owner;result["goal_id"]=id;
    if(owner.empty()){result["error"]="invalid_owner";return result;}
    // Any stop request also fences a route restore across a lidar restart.
    barrier_wall_ns_=wall_ns;
    if(!id.empty()&&!records_.count(id)) {
      Record record;record.owner=owner;record.tombstone=true;record.result=base(id,owner);
      record.result["accepted"]=false;record.result["status"]="cancelled";record.result["ok"]=false;
      record.result["reason"]="cancelled_before_acceptance";store(id,std::move(record));
      result["reason"]="cancelled_before_acceptance";
    }
    if(!active_.empty()&&(id.empty()||id==active_)&&records_.at(active_).owner==owner) {
      finish("cancelled",reason.empty()?"cancelled":reason,wall_ns);
      result["cancelled"]=true;result["manual_step_cancelled"]=true;
    }
    return result;
  }

  Json::Value query(const std::string &id) const {
    auto found=records_.find(id);
    if(found==records_.end()) {
      Json::Value result(Json::objectValue);result["ok"]=false;result["found"]=false;
      result["error"]="request_id_unknown";result["request_id"]=id;result["goal_id"]=id;return result;
    }
    Json::Value result=found->second.result;result["found"]=true;return result;
  }

  // Takeover and pause end any route restore too; the caller reports edges.
  void noteBarrier(std::int64_t wall_ns){barrier_wall_ns_=wall_ns;}
  std::int64_t barrierWallNs() const {return barrier_wall_ns_;}
  bool active() const {return !active_.empty();}

  // Current or most recent step for bridge_state.
  Json::Value report() const {
    const std::string id=!active_.empty()?active_:last_;
    if(id.empty())return Json::nullValue;
    const auto &result=records_.at(id).result;
    Json::Value out(Json::objectValue);
    for(const char *key:{"request_id","owner_id","status","reason","segment_index","segment_count",
                         "duration_s","remaining_s","started_wall_ns","ended_wall_ns"})
      if(result.isMember(key))out[key]=result[key];
    out["active"]=!active_.empty();
    return out;
  }

private:
  struct Planned {Axes axes;std::int64_t end_offset_ns;};
  struct Record {
    std::string owner,signature;Json::Value result;bool tombstone{false};
    std::int64_t started_ns{0};std::vector<Planned> plan;
  };
  static Json::Value identity(const Json::Value &request) {
    Json::Value out(Json::objectValue);out["owner_id"]=request["owner_id"];out["segments"]=request["segments"];
    out["reason"]=request["reason"];return out;
  }
  static Json::Value base(const std::string &id,const std::string &owner) {
    Json::Value result(Json::objectValue);result["ok"]=true;result["kind"]="manual_step";
    result["request_id"]=id;result["goal_id"]=id;result["owner_id"]=owner;return result;
  }
  Json::Value failure(const std::string &id,const std::string &owner,const std::string &error) const {
    Json::Value result=base(id,owner);result["ok"]=false;result["accepted"]=false;result["status"]="rejected";
    result["error"]=error;return result;
  }
  void finish(const std::string &status,const std::string &reason,std::int64_t wall_ns) {
    auto &result=records_.at(active_).result;
    result["status"]=status;result["reason"]=reason;result["remaining_s"]=0.;
    result["ended_wall_ns"]=Json::Int64(wall_ns);
    last_=active_;active_.clear();barrier_wall_ns_=wall_ns;
  }
  void store(const std::string &id,Record record) {
    order_.push_back(id);records_[id]=std::move(record);
    // Bounded memory: forget the oldest finished receipts, never the running one.
    while(records_.size()>kMaxRecords&&!order_.empty()) {
      const std::string oldest=order_.front();order_.erase(order_.begin());
      if(oldest!=active_&&oldest!=last_)records_.erase(oldest);
      else order_.push_back(oldest);
    }
  }
  std::map<std::string,Record> records_;std::vector<std::string> order_;
  std::string active_,last_;std::int64_t barrier_wall_ns_{0};
};

}  // namespace navigation_bridge::manual
