#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_set>
#include <vector>

namespace navigation_bridge::waypoints {
struct Item { std::string id; double x{}, y{}, z{}, yaw{}; bool has_yaw{true}; };
inline bool valid(const Item &p) {
  return !p.id.empty() && p.id.size() <= 128 && std::isfinite(p.x) &&
    std::isfinite(p.y) && std::isfinite(p.z) && std::isfinite(p.yaw);
}
inline bool samePose(const Item &a,const Item &b) {
  return std::hypot(a.x-b.x,a.y-b.y)<1e-6 && std::abs(a.z-b.z)<1e-6 &&
    a.has_yaw==b.has_yaw && (!a.has_yaw ||
    std::abs(std::remainder(a.yaw-b.yaw,2*3.14159265358979323846))<1e-6);
}
// Single executor owns mutations. Generation changes only when active execution
// changes; revision also covers pending edits and invalidates async previews.
class Queue {
public:
  const std::vector<Item> &intermediates() const { return pending_; }
  bool hasFinal() const { return has_final_; }
  const Item &finalGoal() const { return final_; }
  bool completed() const { return completed_; }
  std::uint64_t generation() const { return generation_; }
  std::uint64_t revision() const { return revision_; }
  const Item *active() const {
    if (!has_final_ || completed_) return nullptr;
    return pending_.empty() ? &final_ : &pending_.front();
  }
  bool intermediate() const { return active() && !pending_.empty(); }
  bool add(Item p,std::string &reason,const std::string &before_id="") {
    if (!valid(p)) return fail(reason,"invalid_waypoint");
    if (contains(p.id)) return fail(reason,"duplicate_id");
    if (pending_.size()>=4) return fail(reason,"intermediate_capacity");
    auto position=pending_.end();
    if(!before_id.empty()) {
      position=std::find_if(pending_.begin(),pending_.end(),[&](const Item &i){return i.id==before_id;});
      if(position==pending_.end())return fail(reason,"unknown_before_id");
    }
    auto before=activeCopy(); pending_.insert(position,std::move(p)); completed_=false;
    commit(before); reason="intermediate_added"; return true;
  }
  bool setFinal(Item p,std::string &reason,bool clear_intermediates=true) {
    if (!valid(p)) return fail(reason,"invalid_waypoint");
    if (!clear_intermediates && std::any_of(pending_.begin(),pending_.end(),
        [&](const Item &i){return i.id==p.id;})) return fail(reason,"duplicate_id");
    const bool keep_active = !clear_intermediates && intermediate();
    if(clear_intermediates)pending_.clear();
    final_=std::move(p);has_final_=true;completed_=false;
    ++revision_;if(!keep_active)++generation_;reason="final_set";return true;
  }
  bool appendFinal(Item p,std::string &reason) {
    if (!valid(p)) return fail(reason,"invalid_waypoint");
    const bool retain_final=has_final_&&!completed_;
    if ((retain_final&&final_.id==p.id)||std::any_of(pending_.begin(),pending_.end(),
        [&](const Item &i){return i.id==p.id;})) return fail(reason,"duplicate_id");
    if (retain_final&&pending_.size()>=4) return fail(reason,"intermediate_capacity");
    auto before=activeCopy();
    if (retain_final) pending_.push_back(std::move(final_));
    final_=std::move(p);has_final_=true;completed_=false;
    // The former final retains its identity when promoted to an intermediate.
    commit(before);reason="final_appended";return true;
  }
  bool remove(const std::vector<std::string> &ids,std::string &reason) {
    if (ids.empty() || ids.size()>5) return fail(reason,"invalid_ids");
    std::unordered_set<std::string> unique;
    for (const auto &id:ids) if (!contains(id)||!unique.insert(id).second)
      return fail(reason,"unknown_or_duplicate_id");
    auto before=activeCopy();
    pending_.erase(std::remove_if(pending_.begin(),pending_.end(),[&](const Item &i){return unique.count(i.id);}),pending_.end());
    if (has_final_&&unique.count(final_.id)) {has_final_=false;completed_=false;}
    commit(before);reason="removed";return true;
  }
  void clear() {pending_.clear();has_final_=false;completed_=false;++revision_;++generation_;}
  // Same route, new execution identity: consumers drop their current trajectory
  // and plan again from the robot's present pose (used after a manual step).
  bool replan() {
    if (!active()) return false;
    ++revision_;++generation_;return true;
  }
  // External direct/relative world goal replaces the entire queue. Exact
  // repeats retain the existing completion latch and do not restart motion.
  bool single(Item p,std::string &reason) {
    if (!valid(p)) return fail(reason,"invalid_waypoint");
    if (has_final_&&pending_.empty()&&samePose(final_,p)) {reason="same_direct_goal";return true;}
    pending_.clear();has_final_=true;final_=std::move(p);completed_=false;
    ++revision_;++generation_;reason="single_goal_replaced";return true;
  }
  bool reached(std::uint64_t generation) {
    if (generation!=generation_ || !active()) return false;
    if (pending_.empty()) completed_=true; else pending_.erase(pending_.begin());
    ++revision_;++generation_;return true;
  }
private:
  bool contains(const std::string &id) const {
    return (has_final_&&final_.id==id)||std::any_of(pending_.begin(),pending_.end(),[&](const Item&i){return i.id==id;});
  }
  static bool fail(std::string &reason,const char *value){reason=value;return false;}
  Item activeCopy() const {return active()?*active():Item{};}
  void commit(const Item &before) {
    ++revision_; const auto *after=active();
    if ((!after&&!before.id.empty()) || (after&&(after->id!=before.id||!samePose(*after,before)))) ++generation_;
  }
  std::vector<Item> pending_;
  Item final_;
  bool has_final_{false},completed_{false};
  std::uint64_t generation_{1},revision_{1};
};
} // namespace navigation_bridge::waypoints
