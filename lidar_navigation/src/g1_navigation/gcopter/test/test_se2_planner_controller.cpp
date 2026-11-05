#include "gcopter/se2_planner.hpp"
#include "mpc_tracking/se2_controller.hpp"
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace g1_se2;

static void require(bool condition, const char *message) {
  if(!condition) throw std::runtime_error(message);
}

static double productionScalar(const char *path,const std::string &name) {
  std::ifstream input(path);require(input.good(),"production YAML unavailable");
  std::string line;bool found=false;double value=0;
  while(std::getline(input,line)) {
    const auto colon=line.find(':');if(colon==std::string::npos)continue;
    const auto first=line.find_first_not_of(" \t");
    if(first==std::string::npos || line.substr(first,colon-first)!=name)continue;
    require(!found,"duplicate production parameter");found=true;
    auto scalar=line.substr(colon+1);scalar=scalar.substr(0,scalar.find('#'));
    std::size_t used=0;value=std::stod(scalar,&used);
    require(scalar.find_first_not_of(" \t\r",used)==std::string::npos && std::isfinite(value),
            "invalid production parameter");
  }
  require(found,"production parameter absent");return value;
}

int main(int argc,char **argv) {
  try {
    require(argc==2,"pass se2_navigation.yaml path");
    DistanceGrid map;
    require(map.assign(200,200,-10,-10,.1,std::vector<float>(40000,20)),"free map");
    SearchConfig search;
    ControllerConfig control;
    control.radius=search.clearance;
    // Load the values passed by the production launch, and guard the node's
    // fallback defaults against drifting from that configuration.
    control.max_path_error=productionScalar(argv[1],"max_path_error_m");
    control.contour_weight=productionScalar(argv[1],"weight_contour");
    control.dynamic_model_margin=productionScalar(argv[1],"model_margin_m");
    control.dynamic_avoidance_buffer=productionScalar(argv[1],"avoidance_buffer_m");
    control.dynamic_avoidance_weight=productionScalar(argv[1],"avoidance_weight");
    const ControllerConfig fallback;
    require(std::abs(control.max_path_error-fallback.max_path_error)<1e-9 &&
            std::abs(control.contour_weight-fallback.contour_weight)<1e-9 &&
            std::abs(control.dynamic_model_margin-fallback.dynamic_model_margin)<1e-9 &&
            std::abs(control.dynamic_avoidance_buffer-fallback.dynamic_avoidance_buffer)<1e-9 &&
            std::abs(control.dynamic_avoidance_weight-fallback.dynamic_avoidance_weight)<1e-9,
            "production YAML and controller defaults differ");
    const Pose start{0,0,0}, goal{4,0,0};
    const State measured{start,{search.minimum_speed,0,0}};
    DynamicScene clear;
    const auto initial=searchForward(map,start,goal,search,0,&clear);
    require(initial.valid,"initial forward plan");
    ResponseController tracker(control);
    require(tracker.setPath(1,initial.poses,goal),"initial MPC path");
    const auto before=tracker.solve(measured,map,1,{},nullptr,&clear);
    require(before.feasible && before.command.forward>=control.min_forward,"initial moving command");

    // A fresh moving disc invalidates the old arrival timing. Search from the
    // same measured pose, then switch the path while the controller is moving.
    DynamicScene appeared;
    appeared.obstacles.push_back({5,1.6,1.75,0,-.5,.2,.05,0});
    require(!remainingDynamicSafe(appeared,initial.poses,0,start,search.minimum_speed,
                                  search.clearance,search.maximum_yaw_rate),"new disc conflicts with old path");
    const auto began=std::chrono::steady_clock::now();
    const auto replacement=searchForward(map,start,goal,search,0,&appeared);
    const double search_ms=std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-began).count();
    require(replacement.valid,"dynamic replacement path");
    require(remainingDynamicSafe(appeared,replacement.poses,0,start,search.minimum_speed,
                                 search.clearance,search.maximum_yaw_rate),"replacement arrival timing");
    require(tracker.setPath(2,replacement.poses,goal),"MPC accepts replacement geometry");
    const std::vector<IssuedCommand> history{{1,before.command}};
    const auto after=tracker.solve(measured,map,1.01,history,nullptr,&appeared);
    require(after.feasible,"MPC continues on replacement path");
    require(after.command.forward>=control.min_forward,"no zero inserted at valid replacement");
    require(std::abs(after.command.yaw-before.command.yaw)<=
            control.max_yaw_command_rate*.01+1e-9,"yaw command slew at path replacement");
    for(std::size_t i=1;i<after.prediction.size();++i)
      require(appeared.segmentSafe(after.prediction[i-1],after.prediction[i],
        (i-1)*control.dt,i*control.dt,control.radius),"MPC swept dynamic prediction");
    std::cout<<"dynamic_replacement search_ms="<<search_ms<<" expanded="<<replacement.expanded
             <<" first_forward="<<after.command.forward<<" first_yaw="<<after.command.yaw
             <<" solve_ms="<<after.elapsed_ms<<'\n';

    // Publishing the same geometry under a new plan ID is a valid background
    // replacement. It must preserve a moving command as well.
    DynamicScene unrelated;unrelated.obstacles.push_back({7,-4,5,0,0,.2,0,0});
    require(tracker.setPath(3,replacement.poses,goal),"benign replacement ID");
    const auto benign=tracker.solve(measured,map,1.02,{{1,before.command},{1.01,after.command}},
                                    nullptr,&unrelated);
    require(benign.feasible && benign.command.forward>=control.min_forward,
            "benign replacement keeps moving");

    ResponseController playback(control);
    require(playback.setPath(10,initial.poses,goal),"playback initial path");
    State moving=measured;std::vector<IssuedCommand> issued;auto active_path=initial.poses;
    std::size_t progress=0;std::uint64_t active_id=10;
    Command last;int inserted_zeros=0,replans=0;double largest_yaw_step=0;
    for(int k=0;k<350;++k) {
      const double now=2+k*.01;
      DynamicScene observed;
      if(k>=50) {
        observed=appeared;
        // After the first source observation, preserve one world trajectory.
        observed.obstacles[0].x=2.0;
        observed.obstacles[0].y=1.75-.5*(k-50)*.01;
      }
      if(k>=50 && k%10==0) {
        progress=forwardProgress(active_path,moving.pose,progress,3);
        if(!remainingDynamicSafe(observed,active_path,progress,moving.pose,
                                 search.minimum_speed,search.clearance,search.maximum_yaw_rate)) {
          const auto new_plan=searchForward(map,moving.pose,goal,search,moving.velocity.yaw,&observed);
          require(new_plan.valid,"moving-state dynamic replan");
          active_path=new_plan.poses;progress=0;
          require(playback.setPath(++active_id,active_path,goal),"moving-state MPC replacement");
          ++replans;
        }
      }
      const auto step=playback.solve(moving,map,now,issued,nullptr,&observed);
      if(!step.feasible && distance(moving.pose,goal)>control.stop_radius) {
        ++inserted_zeros;
        std::cout<<"playback_failure k="<<k<<" reason="<<step.reason
                 <<" pose="<<moving.pose.x<<","<<moving.pose.y<<","<<moving.pose.yaw<<'\n';
      }
      const Command command=step.feasible?step.command:Command{};
      if(step.feasible) {
        require(command.forward==0 || command.forward>=control.min_forward,"playback hard speed floor");
        largest_yaw_step=std::max(largest_yaw_step,std::abs(command.yaw-last.yaw));
      }
      last=command;issued.push_back({now,command});if(issued.size()>110)issued.erase(issued.begin());
      moving=playback.advanceResponse(moving,command,.01);
    }
    std::cout<<"continuous_dynamic calls=350 replans="<<replans<<" zero_cycles="<<inserted_zeros
             <<" max_yaw_step="<<largest_yaw_step<<" final_x="<<moving.pose.x<<'\n';
    require(inserted_zeros==0,"valid dynamic replacement avoids inserted stop");
    require(largest_yaw_step<=control.max_yaw_command_rate*.01+1e-8,
            "continuous path replacement yaw slew");
    std::cout<<"PASS planner/controller path replacement and dynamic constraints\n";
  } catch(const std::exception &e) {
    std::cerr<<"FAIL "<<e.what()<<'\n';return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
