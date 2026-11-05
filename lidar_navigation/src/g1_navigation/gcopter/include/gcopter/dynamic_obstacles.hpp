#pragma once
#include "gcopter/se2_geometry.hpp"
#include <cstdint>

namespace g1_se2 {
struct DynamicDisc {
  std::uint64_t id{0};
  double x{0}, y{0}, vx{0}, vy{0}, radius{0}, uncertainty{0}, velocity_uncertainty{0};
};

// One immutable observation snapshot. age is ROS now minus source stamp;
// future times below are relative to the current planning/solve start.
struct DynamicScene {
  std::vector<DynamicDisc> obstacles;
  double age{0.0}, horizon{2.0};
  bool valid() const {
    if(!std::isfinite(age)||age<0||!std::isfinite(horizon)||horizon<=0||obstacles.size()>128) return false;
    for(const auto &o:obstacles) {
      for(double v:{o.x,o.y,o.vx,o.vy,o.radius,o.uncertainty,o.velocity_uncertainty})
        if(!std::isfinite(v))return false;
      if(o.radius<0||o.uncertainty<0||o.velocity_uncertainty<0 ||
         std::abs(o.x)>1e6||std::abs(o.y)>1e6||std::hypot(o.vx,o.vy)>100 ||
         o.radius>1000||o.uncertainty>1000||o.velocity_uncertainty>100)return false;
    }
    return true;
  }
  bool segmentSafe(const Pose &a,const Pose &b,double t0,double t1,double robot_radius) const {
    if(!finite(a)||!finite(b)||!std::isfinite(t0)||!std::isfinite(t1)||t0<0||t1<t0||
       !std::isfinite(robot_radius)||robot_radius<0)return false;
    // Planning beyond the prediction horizon still uses the static SDF. Dynamic
    // feasibility is reassessed as that segment enters the rolling horizon.
    if(t0>horizon)return true;
    const double end=std::min(t1,horizon);
    const Pose clipped=t1>t0?interpolate(a,b,(end-t0)/(t1-t0)):b;
    for(const auto &o:obstacles) {
      const double x0=a.x-o.x-o.vx*(age+t0), y0=a.y-o.y-o.vy*(age+t0);
      const double x1=clipped.x-o.x-o.vx*(age+end), y1=clipped.y-o.y-o.vy*(age+end);
      const double dx=x1-x0,dy=y1-y0,den=dx*dx+dy*dy;
      const double u=den>1e-18?std::clamp(-(x0*dx+y0*dy)/den,0.0,1.0):0.0;
      const double envelope=robot_radius+o.radius+o.uncertainty+o.velocity_uncertainty*(age+end);
      if(!std::isfinite(x0)||!std::isfinite(y0)||!std::isfinite(x1)||!std::isfinite(y1)||
         !std::isfinite(den)||!std::isfinite(u)||!std::isfinite(envelope)) return false;
      // Minimum relative distance over the whole time segment, not endpoints.
      if(std::hypot(x0+u*dx,y0+u*dy)<=envelope)return false;
    }
    return true;
  }
  bool safe(const Pose &p,double t,double radius) const {return segmentSafe(p,p,t,t,radius);}
};
} // namespace g1_se2
