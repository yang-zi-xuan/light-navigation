#include "gcopter/se2_planner.hpp"
#include <iostream>
#include <stdexcept>

using namespace g1_se2;
void require(bool value,const char *message) {if(!value)throw std::runtime_error(message);}
DistanceGrid freeMap(int size=200,double resolution=.1) {
  DistanceGrid m;require(m.assign(size,size,-size*resolution/2,-size*resolution/2,resolution,
    std::vector<float>(size*size,20.0f)),"map creation");return m;
}
void inspect(const SearchResult &r,const Pose &start,const Pose &goal,const SearchConfig &c,const DistanceGrid &m,double initial_rate=0) {
  require(r.valid,"search expected feasible");require(distance(r.poses.front(),start)<1e-10,"exact unshifted start");
  require(distance(r.poses.back(),goal)<=c.stop_radius*.5,"goal interior margin");
  require(remainingSafe(m,r.poses,0,c.clearance),"full path collision check");
  double last_rate=initial_rate,last_dt=0;
  for(std::size_t i=1;i<r.poses.size();++i) {
    const auto &a=r.poses[i-1],&b=r.poses[i];const double d=distance(a,b),dyaw=wrap(b.yaw-a.yaw);
    require(d>0,"no in-place turn");
    const double heading=a.yaw+dyaw*.5;
    const double forward=(b.x-a.x)*std::cos(heading)+(b.y-a.y)*std::sin(heading);
    const double sideways=-(b.x-a.x)*std::sin(heading)+(b.y-a.y)*std::cos(heading);
    require(forward>0,"forward only");require(std::abs(sideways)<1e-9,"no lateral primitive");
    require(std::abs(dyaw)/d<c.maximum_yaw_rate/c.minimum_speed+1e-3,"bounded curvature");
    const double ds=std::abs(dyaw)<1e-10?d:d*dyaw/(2*std::sin(dyaw/2));
    const double dt=ds/c.minimum_speed,rate=dyaw/dt;
    require(std::abs(rate-last_rate)<=c.maximum_yaw_acceleration*(dt+last_dt)*.5+1e-7,
      "continuous yaw response across primitive seams");
    last_rate=rate;last_dt=dt;
  }
}
int main() {
 try {
  SearchConfig cfg;auto m=freeMap();const Pose start{0,0,0};
  for(const Pose goal: {Pose{4,0,1},Pose{0,4,0},Pose{-4,0,0}}) {
    const auto began=std::chrono::steady_clock::now();const auto r=searchForward(m,start,goal,cfg);
    const auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
    std::cout<<"goal="<<goal.x<<","<<goal.y<<" valid="<<r.valid<<" expanded="<<r.expanded<<" ms="<<ms<<" reason="<<r.reason<<"\n";
    inspect(r,start,goal,cfg,m);
  }
  const auto stationary=searchForward(m,start,Pose{.2,0,2},cfg);
  require(stationary.valid && stationary.poses.size()==1,"inside stop region");
  auto invalid=cfg;invalid.maximum_speed=.7;require(!searchForward(m,start,{4,0,0},invalid).valid,"inconsistent speed bounds");
  const auto rotated=searchForward(m,{0,0,pi/2},{0,4,pi/2},cfg);
  inspect(rotated,{0,0,pi/2},{0,4,pi/2},cfg,m);
  require(std::abs(rotated.poses.back().x)<1e-9,"heading used at start");
  inspect(searchForward(m,start,{4,0,0},cfg,.3),start,{4,0,0},cfg,m,.3);
  // Exact distance field for a full-height wall. Samples alone at distant
  // endpoints are clear; every connecting path crosses its forbidden band.
  std::vector<float> wall(200*200);
  for(int y=0;y<200;++y)for(int x=0;x<200;++x)wall[y*200+x]=static_cast<float>(std::abs(-10+(x+.5)*.1-1.5)-.1);
  DistanceGrid blocked;require(blocked.assign(200,200,-10,-10,.1,wall),"wall map");
  require(!blocked.segmentSafe(start,{4,0,0},cfg.clearance),"wall within segment");
  auto limited=cfg;limited.max_expansions=4000;
  require(!searchForward(blocked,start,{4,0,0},limited).valid,"unreachable wall goal");
  require(!searchForward(blocked,{1.5,0,0},{4,0,0},cfg).valid,"unsafe start");
  auto path=searchForward(m,start,{4,0,0},cfg).poses;
  const auto p=forwardProgress(path,{2,0,0},0,3.0);
  require(p>0,"progress advance");require(forwardProgress(path,{0,0,0},p,3.0)>=p,"no backwards progress");
  require(!remainingSafe(blocked,path,0,cfg.clearance),"active path invalidates on changed map");
  std::vector<float> obstacle(200*200);
  for(int y=0;y<200;++y)for(int x=0;x<200;++x)
    obstacle[y*200+x]=static_cast<float>(std::hypot(-10+(x+.5)*.1-2,-10+(y+.5)*.1)-.3);
  DistanceGrid detour;require(detour.assign(200,200,-10,-10,.1,obstacle),"detour map");
  require(!searchForward(detour,start,{4,0,0},cfg).valid,"close obstacle is unreachable with yaw response bound");
  for(int y=0;y<200;++y)for(int x=0;x<200;++x)
    obstacle[y*200+x]=static_cast<float>(std::hypot(-10+(x+.5)*.1-3,-10+(y+.5)*.1)-.3);
  require(detour.assign(200,200,-10,-10,.1,obstacle),"distant obstacle map");
  const auto around=searchForward(detour,start,{6,0,0},cfg);
  std::cout<<"detour result="<<around.valid<<" reason="<<around.reason<<" expanded="<<around.expanded<<"\n";
  inspect(around,start,{6,0,0},cfg,detour);
  std::cout<<"detour expanded="<<around.expanded<<" poses="<<around.poses.size()<<"\n";
  // Deterministic bounded failure, separate from noisy wall-clock benchmark.
  limited.max_expansions=1;require(searchForward(m,start,{-4,0,0},limited).reason=="expansion_limit","bounded search");
  DynamicScene unrelated;unrelated.obstacles.push_back({1,-4,5,0,.5,.2,.1,.05});
  auto dynamic_path=searchForward(m,start,{4,0,0},cfg,0,&unrelated);
  inspect(dynamic_path,start,{4,0,0},cfg,m);
  require(remainingDynamicSafe(unrelated,dynamic_path.poses,0,start,.8,.6,.8),"unrelated dynamic scene stays safe");
  DynamicScene crossing;crossing.obstacles.push_back({2,1.0,1.8,0,-1.6,.2,.1,.05});
  require(!remainingDynamicSafe(crossing,path,0,start,.8,.6,.8),"predicted crossing invalidates straight path");
  const auto cross_result=searchForward(m,start,{4,0,0},cfg,0,&crossing);
  if(cross_result.valid)require(remainingDynamicSafe(crossing,cross_result.poses,0,start,.8,.6,.8),"crossing alternative must be time safe");
  DynamicScene avoidable;avoidable.obstacles.push_back({5,1.6,1.75,0,-.5,.2,.05,0});
  require(!remainingDynamicSafe(avoidable,path,0,start,.8,.6,.8),"avoidable moving disc conflicts with straight timing");
  const auto avoidance=searchForward(m,start,{4,0,0},cfg,0,&avoidable);
  inspect(avoidance,start,{4,0,0},cfg,m);
  require(remainingDynamicSafe(avoidable,avoidance.poses,0,start,.8,.6,.8),"dynamic forward avoidance");
  std::cout<<"dynamic_avoidance expanded="<<avoidance.expanded<<" poses="<<avoidance.poses.size()<<"\n";
  DynamicScene head_on;head_on.obstacles.push_back({3,2,0,-1,0,.3,.1,.05});
  require(!searchForward(m,start,{4,0,0},cfg,0,&head_on).valid,"head-on unreachable set rejects");
  DynamicScene occupied;occupied.obstacles.push_back({4,0,0,0,0,.2,0,0});
  require(searchForward(m,start,{4,0,0},cfg,0,&occupied).reason=="dynamic_start_occupied","dynamic current overlap");
  std::cout<<"dynamic_crossing valid="<<cross_result.valid<<" reason="<<cross_result.reason<<" expanded="<<cross_result.expanded<<"\n";
  auto big=freeMap(1000);std::vector<double> timings;
  for(int i=0;i<40;++i) {
    const auto began=std::chrono::steady_clock::now();const auto r=searchForward(big,start,{10,0,0},cfg);
    require(r.valid,"100m-map straight search");
    timings.push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count());
  }
  std::sort(timings.begin(),timings.end());
  std::cout<<"benchmark_1000x1000_40_runs_ms median="<<timings[20]<<" p95="<<timings[37]<<" max="<<timings.back()<<"\n";
  const auto held_path=searchForward(big,start,{10,0,0},cfg).poses;
  const auto check_start=std::chrono::steady_clock::now();
  for(int i=0;i<1000;++i)require(remainingSafe(big,held_path,0,cfg.clearance),"retained path check");
  std::cout<<"retained_path_check_1000_mean_ms="
    <<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-check_start).count()/1000<<"\n";
  timings.clear();
  for(int i=0;i<40;++i){const auto began=std::chrono::steady_clock::now();
    require(searchForward(big,start,{10,0,0},cfg,0,&unrelated).valid,"dynamic benchmark path");
    timings.push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count());}
  std::sort(timings.begin(),timings.end());
  std::cout<<"dynamic_1000x1000_40_runs_ms median="<<timings[20]<<" p95="<<timings[37]<<" max="<<timings.back()<<"\n";
  DynamicScene crowded_prediction;
  for(int i=0;i<128;++i)crowded_prediction.obstacles.push_back({static_cast<std::uint64_t>(i),
    -20+(i%16)*2.0,10+(i/16)*2.0,.1,-.1,.2,.05,.05});
  timings.clear();
  for(int i=0;i<20;++i){const auto began=std::chrono::steady_clock::now();
    require(searchForward(big,start,{10,0,0},cfg,0,&crowded_prediction).valid,"128-disc benchmark path");
    timings.push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count());}
  std::sort(timings.begin(),timings.end());
  std::cout<<"dynamic_128_discs_20_runs_ms median="<<timings[10]<<" p95="<<timings[18]<<" max="<<timings.back()<<"\n";
  std::cout<<"PASS se2_planner geometry, forward/side/rear goals, collision, bounds and progress\n";
 } catch(const std::exception &e) {std::cerr<<"FAIL "<<e.what()<<"\n";return 1;}
 return 0;
}
