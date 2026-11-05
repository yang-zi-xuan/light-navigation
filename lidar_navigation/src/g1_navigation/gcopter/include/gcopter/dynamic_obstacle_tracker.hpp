#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace g1_dynamic {
struct Point { double x=0, y=0; };
struct Obstacle {
  std::uint64_t id=0;
  Point center, velocity;
  double radius=0, uncertainty_radius=0, velocity_uncertainty=0;
};
struct Snapshot {
  double stamp=0;
  bool valid=false;
  std::string reason="no_observation";
  std::vector<Obstacle> obstacles;
};
struct Config {
  double roi_radius=12.0;       // m, robot-centred local tracking range.
  double voxel_size=0.15;       // m, bounded spatial aggregation.
  double cluster_distance=0.30;// m, neighbouring voxel centre connectivity.
  double timeout=0.5;          // s, both ROS source age and steady arrival age.
  double future_tolerance=0.05;// s, tolerated source clock lead.
  double miss_retention=0.6;   // s, retain an unmatched previously seen object.
  double association_gate=0.8;// m, residual from predicted centre.
  double max_speed=3.0;        // m/s, configured unknown motion envelope.
  double position_uncertainty=0.15; // m, initial point/centroid error.
  double velocity_noise=0.5;  // m/s, lower bound after multiple observations.
  double max_disc_radius=0.6; // m, split large connected surfaces into local discs.
  double stationary_min_span=0.5; // s, minimum history for nominal stationary classification.
  double stationary_speed=0.08; // m/s, fitted speed threshold for stationary geometry.
  double stationary_residual=0.03; // m, maximum regression residual for stationary geometry.
  double stationary_velocity_noise=0.05; // m/s, nominal static-surface growth after classification.
  std::size_t max_points=100000, max_cells=4096, max_tracks=128;
  bool valid() const {
    for(double x:{roi_radius,voxel_size,cluster_distance,timeout,future_tolerance,
                  miss_retention,association_gate,max_speed,position_uncertainty,velocity_noise,
                  max_disc_radius,stationary_min_span,stationary_speed,stationary_residual,stationary_velocity_noise})
      if(!std::isfinite(x)||x<=0) return false;
    return roi_radius<=100 && voxel_size>=0.02 && cluster_distance>=voxel_size &&
      cluster_distance/voxel_size<=4 && timeout<=5 && miss_retention<=5 && max_speed<=20 &&
      velocity_noise<=max_speed && stationary_velocity_noise<=velocity_noise &&
      max_disc_radius>=voxel_size/std::sqrt(2.0) && max_disc_radius<=5 && stationary_min_span<=1 &&
      max_points>0 && max_points<=1000000 &&
      max_cells>0 && max_cells<=20000 && max_tracks>0 && max_tracks<=512;
  }
};

// ROS-independent tracker. All output centres are at Snapshot::stamp. Repeated
// polling never advances that timestamp; consumers extrapolate from the source time.
class Tracker {
 public:
  explicit Tracker(Config config={}):cfg_(config) {
    if(!cfg_.valid()) throw std::invalid_argument("invalid dynamic tracker configuration");
  }
  const Snapshot &snapshot() const { return output_; }
  const Config &config() const { return cfg_; }
  Snapshot invalidate(const std::string &reason) {
    output_.valid=false; output_.reason=reason; output_.obstacles.clear(); return output_;
  }
  void reset() {
    tracks_.clear(); output_={}; have_observation_=false; last_stamp_=0;
    // Keep IDs monotonic across clock resets to avoid identity reuse.
  }
  Snapshot poll(double ros_now,double steady_now) {
    if(!checkClock(ros_now,steady_now)) return output_;
    if(!have_observation_) return invalidate("no_observation");
    if(steady_now-last_arrival_>cfg_.timeout || ros_now-last_stamp_>cfg_.timeout)
      return invalidate("observation_stale");
    return output_;
  }
  Snapshot observe(const std::vector<Point> &points,double stamp,double ros_now,
                   double steady_now,Point robot) {
    if(!checkClock(ros_now,steady_now)) return output_;
    if(!finite(robot)||!std::isfinite(stamp)||stamp<=0)
      return invalidate("invalid_observation_time_or_roi");
    // Repeated exports of one ROG occupancy snapshot are normal. They neither
    // change geometry nor refresh the source/steady freshness lease.
    if(have_observation_ && stamp==last_stamp_) return poll(ros_now,steady_now);
    if(stamp>ros_now+cfg_.future_tolerance || ros_now-stamp>cfg_.timeout)
      return invalidate("invalid_observation_time_or_roi");
    if(have_observation_ && stamp<last_stamp_) return invalidate("reordered_observation");
    if(points.size()>cfg_.max_points) return invalidate("point_capacity_exceeded");
    // Grid cells retain exact point extents. One-point clusters are obstacles too.
    struct Cell { double minx,maxx,miny,maxy; bool visited=false; };
    using Key=std::pair<int,int>;
    std::map<Key,Cell> cells;
    for(const auto &p:points) {
      if(!finite(p)||std::abs(p.x)>1e6||std::abs(p.y)>1e6)
        return invalidate("nonfinite_or_unbounded_observation");
      const double dx=p.x-robot.x,dy=p.y-robot.y;
      if(std::hypot(dx,dy)>cfg_.roi_radius) continue;
      // Global fixed cells keep static surface fragments stable as the ROI moves.
      const Key key{static_cast<int>(std::floor(p.x/cfg_.voxel_size)),
                    static_cast<int>(std::floor(p.y/cfg_.voxel_size))};
      auto inserted=cells.emplace(key,Cell{p.x,p.x,p.y,p.y,false});
      auto &c=inserted.first->second;
      c.minx=std::min(c.minx,p.x);c.maxx=std::max(c.maxx,p.x);
      c.miny=std::min(c.miny,p.y);c.maxy=std::max(c.maxy,p.y);
      if(cells.size()>cfg_.max_cells) return invalidate("voxel_capacity_exceeded");
    }
    std::vector<Obstacle> detections;
    auto circle=[&](const Cell &bounds) {
      Obstacle d;
      d.center={0.5*(bounds.minx+bounds.maxx),0.5*(bounds.miny+bounds.maxy)};
      d.radius=0.5*std::hypot(bounds.maxx-bounds.minx,bounds.maxy-bounds.miny)+cfg_.voxel_size/std::sqrt(2.0);
      d.uncertainty_radius=cfg_.position_uncertainty;d.velocity_uncertainty=cfg_.max_speed;
      return d;
    };
    const int reach=static_cast<int>(std::ceil(cfg_.cluster_distance/cfg_.voxel_size));
    for(auto &entry:cells) {
      if(entry.second.visited) continue;
      auto bounds=entry.second;
      entry.second.visited=true;
      std::vector<Key> queue{entry.first};
      for(std::size_t i=0;i<queue.size();++i) {
        for(int dx=-reach;dx<=reach;++dx) for(int dy=-reach;dy<=reach;++dy) {
          if(std::hypot(dx,dy)*cfg_.voxel_size>cfg_.cluster_distance+1e-9) continue;
          auto found=cells.find({queue[i].first+dx,queue[i].second+dy});
          if(found==cells.end()||found->second.visited) continue;
          auto &c=found->second;c.visited=true;queue.push_back(found->first);
          bounds.minx=std::min(bounds.minx,c.minx);bounds.maxx=std::max(bounds.maxx,c.maxx);
          bounds.miny=std::min(bounds.miny,c.miny);bounds.maxy=std::max(bounds.maxy,c.maxy);
        }
      }
      auto d=circle(bounds);
      if(d.radius<=cfg_.max_disc_radius) detections.push_back(d);
      else {
        // A connected wall or L-shaped room boundary is not one physical disc.
        // Partition its cells into global tiles and retain every tile. Each
        // emitted radius encloses all constituent occupancy cells; no truncation.
        const int tile_cells=std::max(1,static_cast<int>(std::floor(
          cfg_.max_disc_radius*std::sqrt(2.0)/cfg_.voxel_size))-1);
        std::map<Key,Cell> tiles;
        for(const auto &key:queue) {
          const Key tile{static_cast<int>(std::floor(static_cast<double>(key.first)/tile_cells)),
                         static_cast<int>(std::floor(static_cast<double>(key.second)/tile_cells))};
          const auto &cell=cells.at(key);auto inserted=tiles.emplace(tile,cell);auto &b=inserted.first->second;
          b.minx=std::min(b.minx,cell.minx);b.maxx=std::max(b.maxx,cell.maxx);
          b.miny=std::min(b.miny,cell.miny);b.maxy=std::max(b.maxy,cell.maxy);
        }
        for(const auto &tile:tiles) detections.push_back(circle(tile.second));
      }
      if(detections.size()>cfg_.max_tracks) return invalidate("cluster_capacity_exceeded");
    }
    // Global nearest residual assignment, with deterministic tie order. Ambiguous
    // associations retain a full unknown-speed envelope instead of false certainty.
    struct Edge { double distance; std::size_t track,detection; };
    std::vector<Edge> edges;
    std::vector<int> track_degree(tracks_.size(),0), detection_degree(detections.size(),0);
    for(std::size_t i=0;i<tracks_.size();++i) {
      const auto &t=tracks_[i];const double dt=stamp-t.last_seen;
      if(dt<=0 || dt>cfg_.miss_retention) continue;
      for(std::size_t j=0;j<detections.size();++j) {
        const double residual=std::hypot(detections[j].center.x-t.obstacle.center.x-t.obstacle.velocity.x*dt,
                                        detections[j].center.y-t.obstacle.center.y-t.obstacle.velocity.y*dt);
        const double displacement=std::hypot(detections[j].center.x-t.obstacle.center.x,
                                            detections[j].center.y-t.obstacle.center.y);
        if(residual<=cfg_.association_gate && displacement<=cfg_.max_speed*dt+2*cfg_.position_uncertainty) {
          edges.push_back({residual,i,j});++track_degree[i];++detection_degree[j];
        }
      }
    }
    std::sort(edges.begin(),edges.end(),[](const Edge &a,const Edge &b){
      if(a.distance!=b.distance)return a.distance<b.distance;
      return std::make_pair(a.track,a.detection)<std::make_pair(b.track,b.detection);
    });
    std::vector<bool> used_track(tracks_.size(),false),used_detection(detections.size(),false);
    std::vector<Track> next;
    for(const auto &edge:edges) {
      if(used_track[edge.track]||used_detection[edge.detection])continue;
      const auto &old=tracks_[edge.track];auto d=detections[edge.detection];
      auto history=old.history;history.push_back({stamp,d.center});
      // At most eight samples and one second of actual observation time. A
      // temporal regression avoids amplifying 0.1 m grid jitter at 10 Hz.
      while(history.size()>8 || (history.size()>2 && stamp-history.front().stamp>1.0))
        history.erase(history.begin());
      double mean_t=0,mean_x=0,mean_y=0;
      for(const auto &sample:history) {
        mean_t+=sample.stamp-stamp;mean_x+=sample.position.x;mean_y+=sample.position.y;
      }
      mean_t/=history.size();mean_x/=history.size();mean_y/=history.size();
      double denom=0,numer_x=0,numer_y=0;
      for(const auto &sample:history) {
        const double t=sample.stamp-stamp-mean_t;denom+=t*t;
        numer_x+=t*(sample.position.x-mean_x);numer_y+=t*(sample.position.y-mean_y);
      }
      Point v{numer_x/denom,numer_y/denom};
      const double speed=std::hypot(v.x,v.y);
      if(speed>cfg_.max_speed) {v.x*=cfg_.max_speed/speed;v.y*=cfg_.max_speed/speed;}
      d.id=old.obstacle.id;d.velocity=v;
      // Exact unchanged geometry has a unique zero-residual correspondence even
      // when neighbouring wall fragments are also inside the broad motion gate.
      const bool unchanged=edge.distance<1e-6 &&
        std::hypot(d.center.x-old.obstacle.center.x,d.center.y-old.obstacle.center.y)<1e-6;
      const bool ambiguous=!unchanged && (track_degree[edge.track]>1||detection_degree[edge.detection]>1);
      const double span=stamp-history.front().stamp;
      d.velocity_uncertainty=ambiguous?cfg_.max_speed:
        std::min(cfg_.max_speed,std::max(cfg_.velocity_noise,2*cfg_.position_uncertainty/span));
      double residual=0;
      for(const auto &sample:history) {
        const double t=sample.stamp-stamp-mean_t;
        residual=std::max(residual,std::hypot(sample.position.x-mean_x-v.x*t,
                                            sample.position.y-mean_y-v.y*t));
      }
      if(!ambiguous && span>=cfg_.stationary_min_span && speed<=cfg_.stationary_speed &&
         residual<=cfg_.stationary_residual)
        d.velocity_uncertainty=cfg_.stationary_velocity_noise;
      if(ambiguous) {d.velocity={};history={{stamp,d.center}};}
      next.push_back({d,stamp,std::move(history)});used_track[edge.track]=true;used_detection[edge.detection]=true;
    }
    for(std::size_t j=0;j<detections.size();++j) if(!used_detection[j]) {
      auto d=detections[j];d.id=next_id_++;next.push_back({d,stamp,{{stamp,d.center}}});
    }
    for(std::size_t i=0;i<tracks_.size();++i)
      if(!used_track[i] && stamp-tracks_[i].last_seen<=cfg_.miss_retention) next.push_back(tracks_[i]);
    if(next.size()>cfg_.max_tracks) return invalidate("track_capacity_exceeded");
    tracks_=std::move(next);last_stamp_=stamp;last_arrival_=steady_now;have_observation_=true;
    output_={stamp,true,points.empty()?"empty_observation":"tracking",{}};
    for(const auto &track:tracks_) {
      auto d=track.obstacle;const double missed=stamp-track.last_seen;
      d.center.x+=d.velocity.x*missed;d.center.y+=d.velocity.y*missed;
      d.uncertainty_radius+=d.velocity_uncertainty*missed;
      output_.obstacles.push_back(d);
    }
    return output_;
  }
 private:
  struct Sample { double stamp;Point position; };
  struct Track { Obstacle obstacle; double last_seen;std::vector<Sample> history; };
  static bool finite(Point p) {return std::isfinite(p.x)&&std::isfinite(p.y);}
  bool checkClock(double ros_now,double steady_now) {
    if(!std::isfinite(ros_now)||!std::isfinite(steady_now)||ros_now<=0)
      {reset();invalidate("invalid_clock");return false;}
    if(have_clock_ && (ros_now<last_ros_-1e-6 || steady_now<last_steady_)) {
      reset();last_ros_=ros_now;last_steady_=steady_now;invalidate("clock_reset");return false;
    }
    have_clock_=true;last_ros_=ros_now;last_steady_=steady_now;return true;
  }
  Config cfg_;
  Snapshot output_;
  std::vector<Track> tracks_;
  std::uint64_t next_id_=1;
  bool have_observation_=false,have_clock_=false;
  double last_stamp_=0,last_arrival_=0,last_ros_=0,last_steady_=0;
};
} // namespace g1_dynamic
