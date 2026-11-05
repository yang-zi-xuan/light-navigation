#pragma once

#include "gcopter/se2_geometry.hpp"
#include "gcopter/dynamic_obstacles.hpp"
#include <chrono>
#include <cstdint>
#include <queue>
#include <string>
#include <unordered_map>

namespace g1_se2 {
struct SearchConfig {
  double minimum_speed{0.8}, maximum_speed{0.8}, maximum_yaw_rate{0.8};
  double maximum_yaw_acceleration{0.6}, yaw_response_tau{0.3};
  double maximum_yaw_command_rate{0.6};
  double stop_radius{0.4}, clearance{0.6}, primitive_length{0.35};
  int yaw_bins{72}, curvature_samples{5}, max_expansions{60000};
  double budget_ms{150.0}, turn_cost{0.15};
  bool valid() const {
    const double values[]={minimum_speed,maximum_speed,maximum_yaw_rate,stop_radius,
      clearance,primitive_length,budget_ms,turn_cost,maximum_yaw_acceleration,yaw_response_tau,maximum_yaw_command_rate};
    for (double v:values) if (!std::isfinite(v)) return false;
    return minimum_speed>0 && maximum_speed>=minimum_speed && maximum_yaw_rate>0 &&
      maximum_yaw_acceleration>0 && yaw_response_tau>0 && maximum_yaw_command_rate>0 && stop_radius>0 && clearance>=0 && primitive_length>0 && budget_ms>0 && turn_cost>=0 &&
      yaw_bins>=8 && yaw_bins<=720 && curvature_samples>=3 && curvature_samples<=21 &&
      curvature_samples%2==1 && max_expansions>0 && max_expansions<=1000000;
  }
};
struct SearchResult {
  bool valid{false};
  std::string reason;
  std::vector<Pose> poses;
  int expanded{0};
};

inline SearchResult searchForward(const DistanceGrid &map, const Pose &start,
                                 const Pose &goal, const SearchConfig &cfg, double start_yaw_rate=0.0,
                                 const DynamicScene *dynamic=nullptr) {
  SearchResult result;
  if (!cfg.valid() || !map.valid() || !finite(start) || !finite(goal) ||
      !std::isfinite(start_yaw_rate) || std::abs(start_yaw_rate)>cfg.maximum_yaw_rate+1e-9) {
    result.reason="invalid_search_input"; return result;
  }
  if (!map.safe(start,cfg.clearance)) {result.reason="unsafe_start";return result;}
  if(dynamic && (!dynamic->valid() || dynamic->horizon>60)) {result.reason="invalid_dynamic_scene";return result;}
  if(dynamic && !dynamic->safe(start,0,cfg.clearance)) {result.reason="dynamic_start_occupied";return result;}
  if (distance(start,goal)<=cfg.stop_radius) {
    result.valid=true; result.reason="inside_stop_region";result.poses={start};return result;
  }
  const double acceptance_radius=cfg.stop_radius*0.5; // Interior margin; the controller retains its original stop radius.
  struct Node {Pose pose; double cost; int parent; double target_yaw_rate; double length; double yaw_rate; double command_yaw; double time;};
  struct Entry {double score; int index; bool operator<(const Entry &b) const{return score>b.score;}};
  std::vector<Node> nodes;
  nodes.push_back({start,0.0,-1,0.0,0.0,start_yaw_rate,start_yaw_rate,0.0});
  std::priority_queue<Entry> open;
  open.push({std::max(0.0,distance(start,goal)-acceptance_radius),0});
  std::unordered_map<std::uint64_t,double> best;
  const std::uint64_t time_bins=dynamic?static_cast<std::uint64_t>(std::ceil(dynamic->horizon/.1))+2:1;
  auto key=[&](const Pose &p,double rate,double command,double time) {
    const int x=static_cast<int>(std::floor((p.x-map.originX())/map.resolution()));
    const int y=static_cast<int>(std::floor((p.y-map.originY())/map.resolution()));
    int yaw=static_cast<int>(std::floor((wrap(p.yaw)+pi)*cfg.yaw_bins/(2*pi)));
    yaw=std::min(cfg.yaw_bins-1,std::max(0,yaw));
    const int rate_bin=std::clamp(static_cast<int>(std::lround((rate/cfg.maximum_yaw_rate+1)*
      (cfg.curvature_samples-1)/2)),0,cfg.curvature_samples-1);
    const int command_bin=std::clamp(static_cast<int>(std::lround((command/cfg.maximum_yaw_rate+1)*
      (cfg.curvature_samples-1)/2)),0,cfg.curvature_samples-1);
    const std::uint64_t temporal=dynamic?std::min(time_bins-1,static_cast<std::uint64_t>(time/.1)):0;
    return ((((static_cast<std::uint64_t>(y)*map.width()+x)*cfg.yaw_bins+yaw)*cfg.curvature_samples+rate_bin)*cfg.curvature_samples+command_bin)*time_bins+temporal;
  };
  best[key(start,start_yaw_rate,start_yaw_rate,0)]=0.0;
  const auto began=std::chrono::steady_clock::now();
  const double max_curvature=cfg.maximum_yaw_rate/cfg.minimum_speed;
  const double spacing=std::min({map.resolution()*0.5,0.05,cfg.minimum_speed*0.02});
  if(!std::isfinite(max_curvature) || !std::isfinite(cfg.primitive_length/spacing) ||
     cfg.primitive_length/spacing>10000) {result.reason="primitive_sampling_limit";return result;}
  int found=-1;
  // Match the controller's yaw response law, with acceleration-bounded state
  // across primitive seams. Command changes do not jump the predicted yaw rate.
  auto step=[&](Pose &p,double &rate,double &command,double target,double length) {
    const double dt=length/cfg.minimum_speed;
    command+=std::clamp(target-command,-cfg.maximum_yaw_command_rate*dt,cfg.maximum_yaw_command_rate*dt);
    const double next=rate+std::clamp((command-rate)*(-std::expm1(-dt/cfg.yaw_response_tau)),
      -cfg.maximum_yaw_acceleration*dt,cfg.maximum_yaw_acceleration*dt);
    p=advance(p,cfg.minimum_speed,0,0.5*(rate+next),dt);rate=next;
  };
  while (!open.empty()) {
    if (result.expanded>=cfg.max_expansions) {result.reason="expansion_limit";break;}
    if (std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count()>=cfg.budget_ms) {
      result.reason="search_timeout";break;
    }
    const int index=open.top().index;open.pop();
    const Node current=nodes[index]; // Child insertion can reallocate nodes.
    if (current.cost>best[key(current.pose,current.yaw_rate,current.command_yaw,current.time)]+1e-9) continue;
    ++result.expanded;
    if (distance(current.pose,goal)<=acceptance_radius) {found=index;break;}
    // Try straight first, then alternating left/right increasing curvature.
    for (int i=0;i<cfg.curvature_samples;++i) {
      const int rank=(i+1)/2;
      const double target=(i==0?0.0:(i%2?1.0:-1.0)*rank*cfg.maximum_yaw_rate/((cfg.curvature_samples-1)/2));
      const int steps=std::max(1,static_cast<int>(std::ceil(cfg.primitive_length/spacing)));
      const double ds=cfg.primitive_length/steps;
      bool safe=true;Pose next=current.pose;double length=0,rate=current.yaw_rate,command=current.command_yaw;
      if(!map.safe(current.pose,cfg.clearance+ds*0.5)) continue;
      for(int j=1;j<=steps;++j) {
        const auto previous=next;length=j*ds;step(next,rate,command,target,ds);
        // Arc length is ds even through changing yaw rate. Its half length
        // bounds distance to the nearest checked endpoint without extra grid reads.
        if(!map.safe(next,cfg.clearance+ds*0.5)) {safe=false;break;}
        if(dynamic) {
          const double dt=ds/cfg.minimum_speed;
          const double margin=cfg.minimum_speed*cfg.maximum_yaw_rate*dt*dt/8;
          if(!dynamic->segmentSafe(previous,next,current.time+(length-ds)/cfg.minimum_speed,
              current.time+length/cfg.minimum_speed,cfg.clearance+margin)){safe=false;break;}
        }
        if(distance(next,goal)<=acceptance_radius) break;
      }
      if(!safe) continue;
      const double cost=current.cost+length*(1+cfg.turn_cost*std::abs(target)/cfg.maximum_yaw_rate);
      const double next_time=current.time+length/cfg.minimum_speed;
      const auto cell=key(next,rate,command,next_time);const auto old=best.find(cell);
      if(old!=best.end() && old->second<=cost+1e-9) continue;
      best[cell]=cost;
      const int child=static_cast<int>(nodes.size());nodes.push_back({next,cost,index,target,length,rate,command,next_time});
      open.push({cost+std::max(0.0,distance(next,goal)-acceptance_radius),child});
    }
  }
  if(found<0) {if(result.reason.empty()) result.reason="no_forward_path";return result;}
  std::vector<int> chain;
  for(int n=found;n>=0;n=nodes[n].parent) chain.push_back(n);
  std::reverse(chain.begin(),chain.end());result.poses.push_back(start);
  for(std::size_t i=1;i<chain.size();++i) {
    const Node &n=nodes[chain[i]], &parent=nodes[chain[i-1]];
    // Use the original full-primitive substep size, including a goal hit before
    // its endpoint; changing dt here would alter acceleration-clipped response.
    const int full_steps=std::max(1,static_cast<int>(std::ceil(cfg.primitive_length/spacing)));
    const double ds=cfg.primitive_length/full_steps;
    const int steps=std::max(1,static_cast<int>(std::lround(n.length/ds)));
    Pose p=parent.pose;double rate=parent.yaw_rate,command=parent.command_yaw;
    for(int j=1;j<=steps;++j) {step(p,rate,command,n.target_yaw_rate,ds);result.poses.push_back(p);}
  }
  result.valid=true; result.reason="forward_path";return result;
}

// Only search the current forward branch. The caller owns the monotonic index.
inline std::size_t forwardProgress(const std::vector<Pose> &path, const Pose &pose,
                                   std::size_t previous, double window) {
  if(path.empty()) return 0;
  previous=std::min(previous,path.size()-1);
  std::size_t selected=previous;double best=distance(path[previous],pose),arc=0;
  for(std::size_t i=previous+1;i<path.size();++i) {
    arc+=distance(path[i-1],path[i]);if(arc>window) break;
    const double d=distance(path[i],pose);if(d<best) {best=d;selected=i;}
  }
  return selected;
}
inline bool remainingSafe(const DistanceGrid &map,const std::vector<Pose> &path,
                          std::size_t progress,double clearance) {
  if(path.empty() || progress>=path.size()) return false;
  if(!map.safe(path[progress],clearance)) return false;
  for(std::size_t i=progress+1;i<path.size();++i)
    if(!map.segmentSafe(path[i-1],path[i],clearance)) return false;
  return true;
}

// Roll the existing path's arrival times from the current measurement, without
// reusing timestamps from an older search. Dynamic checks end at scene.horizon.
inline bool remainingDynamicSafe(const DynamicScene &scene,const std::vector<Pose> &path,
    std::size_t progress,const Pose &current,double speed,double clearance,double max_yaw_rate) {
  if(!scene.valid() || path.empty() || progress>=path.size() || !std::isfinite(speed) || speed<=0) return false;
  Pose previous=current;double time=0;
  if(!scene.safe(current,0,clearance))return false;
  for(std::size_t i=progress;i<path.size() && time<scene.horizon;++i) {
    const double dt=distance(previous,path[i])/speed;
    const double curve_margin=speed*max_yaw_rate*dt*dt/8;
    if(!scene.segmentSafe(previous,path[i],time,time+dt,clearance+curve_margin))return false;
    time+=dt;previous=path[i];
  }
  // A short plan ends in the stopping region; the occupied endpoint remains.
  return time>=scene.horizon || scene.segmentSafe(previous,previous,time,scene.horizon,clearance);
}
} // namespace g1_se2
