#include "mpc_tracking/se2_controller.hpp"
#include <iostream>
#include <cstdlib>
using namespace g1_se2;
static void require(bool ok,const char *why){if(!ok){std::cerr<<why<<'\n';std::exit(1);}}
static std::vector<Pose> straight(){std::vector<Pose> p;for(int i=0;i<=160;++i)p.push_back({i*.05,0,0});return p;}
int main(){
  DistanceGrid map;require(map.assign(400,400,-20,-20,.1,std::vector<float>(160000,20)),"map");
  ControllerConfig cfg;cfg.radius=.6;const State state{{0,0,0},{.8,0,0}};
  DynamicScene empty;
  ResponseController base(cfg);base.setPath(1,straight(),{8,0,0});
  require(base.solve(state,map,1,{},nullptr,&empty).feasible,"fresh empty dynamic scene");
  DynamicScene invalid;invalid.age=-1;
  require(base.solve(state,map,1,{},nullptr,&invalid).reason=="invalid_dynamic_scene","invalid dynamic input stops");
  invalid.age=0;invalid.horizon=1;
  require(base.solve(state,map,1,{},nullptr,&invalid).reason=="dynamic_prediction_horizon_too_short","dynamic horizon covers rollout");
  DynamicScene sudden;sudden.obstacles={{1,.3,0,0,0,.2,0,0}};
  require(base.solve(state,map,1,{},nullptr,&sudden).reason=="dynamic_current_collision","sudden close obstacle stops");
  int avoided=0;
  for(const DynamicDisc obstacle:{DynamicDisc{1,2,2.9,0,-1.2,.2,0,0},DynamicDisc{1,3.9,0,-.8,0,.2,0,0},
      DynamicDisc{1,1.4,1.4,0,-.8,.1,0,0},DynamicDisc{1,2.5,.2,-.6,0,.1,0,0}}){
    DynamicScene scene;scene.obstacles.push_back(obstacle);ResponseController controller(cfg);controller.setPath(1,straight(),{8,0,0});
    const auto r=controller.solve(state,map,1,{},nullptr,&scene);
    std::cout<<"scene x="<<obstacle.x<<" y="<<obstacle.y<<" vx="<<obstacle.vx<<" vy="<<obstacle.vy
      <<" feasible="<<r.feasible<<" reason="<<r.reason<<" yaw="<<r.command.yaw<<" ms="<<r.elapsed_ms<<'\n';
    if(r.feasible){
      require(r.command.forward==.8&&std::abs(r.command.yaw)<=.006+1e-9,"dynamic hard minimum and slew");
      for(std::size_t i=1;i<r.prediction.size();++i)
        require(scene.segmentSafe(r.prediction[i-1],r.prediction[i],(i-1)*cfg.dt,i*cfg.dt,cfg.radius),"dynamic prediction remains clear");
      if(std::abs(r.command.yaw)>1e-8)++avoided;
    }else require(r.command.forward==0,"unsafe dynamic candidate never moves");
  }
  require(avoided>=1,"at least one future conflict gets proactive steering");
  for(int scenario=0;scenario<2;++scenario){
    auto scenario_cfg=cfg;
    // A straight-path crossing remains feasible inside this tighter local
    // corridor; production uses the wider 1.3 m limit for replanned paths.
    if(scenario==0)scenario_cfg.max_path_error=1.0;
    ResponseController controller(scenario_cfg);controller.setPath(1,straight(),{8,0,0});State moving=state;
    std::vector<IssuedCommand> history;int zeros=0,calls=0;double closest=100;double max_delta=0;Command previous;
    const DynamicDisc source=scenario?DynamicDisc{1,4.8,0,-.8,0,.2,0,0}:DynamicDisc{1,2,4,0,-1.2,.2,0,0};
    for(int k=0;k<600;++k){
      const double t=k*.01,now=1+t;DynamicScene scene;auto obstacle=source;
      obstacle.x+=obstacle.vx*t;obstacle.y+=obstacle.vy*t;scene.obstacles.push_back(obstacle);
      auto r=controller.solve(moving,map,now,history,nullptr,&scene);++calls;
      if(!r.feasible) {
        ++zeros;
        std::cout<<"first_dynamic_failure k="<<k<<" pose="<<moving.pose.x<<","<<moving.pose.y<<","<<moving.pose.yaw
          <<" actual_yaw="<<moving.velocity.yaw<<" previous_command="<<previous.yaw<<" reason="<<r.reason<<'\n';
        require(r.command.forward==0,"infeasible head-on candidate must issue zero");
        // A fixed straight path with an oncoming disc does not provide a
        // certified route beyond this point. Do not integrate a fictitious
        // stopped robot into the oncoming obstacle and call it safe playback.
        if(scenario==1)break;
      }
      const Command command=r.feasible?r.command:Command{};
      if(r.feasible)max_delta=std::max(max_delta,std::abs(command.yaw-previous.yaw));
      previous=command;history.push_back({now,command});if(history.size()>100)history.erase(history.begin());
      moving=controller.advanceResponse(moving,command,.01);
      closest=std::min(closest,std::hypot(moving.pose.x-obstacle.x,moving.pose.y-obstacle.y)-cfg.radius-obstacle.radius);
    }
    std::cout<<"dynamic_sequence scenario="<<(scenario?"head_on_fixed_path":"crossing")<<" calls="<<calls<<" zero_cycles="<<zeros
      <<" min_nominal_margin="<<closest<<" max_feasible_yaw_delta="<<max_delta<<'\n';
    require(closest>0,"nominal moving prefix preserves physical-disc separation");
    require(max_delta<=.006+1e-8,"dynamic sequence slew");
    if(scenario==0)require(zeros==0&&calls==600,"avoidable crossing must preserve every moving command");
    else require(zeros==1&&calls<600,"fixed-path head-on must report no feasible forward candidate");
  }
  for(int count:{0,16,128}){
    ResponseController controller(cfg);controller.setPath(1,straight(),{8,0,0});
    DynamicScene scene;for(int i=0;i<count;++i)scene.obstacles.push_back({static_cast<std::uint64_t>(i),8+(i%10)*.4,5+(i/10)*.2,0,0,.1,.05,.02});
    std::vector<IssuedCommand> history;std::vector<double> timing;int failures=0,budgets=0;
    for(int i=0;i<300;++i){const double now=1+i*.01;auto r=controller.solve(state,map,now,history,nullptr,&scene);
      failures+=!r.feasible;budgets+=r.budget_exhausted;timing.push_back(r.elapsed_ms);
      history.push_back({now,r.feasible?r.command:Command{}});if(history.size()>100)history.erase(history.begin());}
    std::sort(timing.begin(),timing.end());
    std::cout<<"{\"dynamic_count\":"<<count<<",\"calls\":300,\"failed\":"<<failures
      <<",\"budget_exhausted\":"<<budgets<<",\"p50_ms\":"<<timing[149]<<",\"p95_ms\":"<<timing[284]
      <<",\"p99_ms\":"<<timing[296]<<",\"max_ms\":"<<timing.back()<<"}\n";
    require(failures==0,"fresh safe scenes preserve continuous command");
  }
  std::cout<<"SE2 dynamic controller checks passed\n";
}





