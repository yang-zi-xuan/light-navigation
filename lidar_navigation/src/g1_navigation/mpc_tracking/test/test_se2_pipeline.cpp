#include "gcopter/se2_planner.hpp"
#include "mpc_tracking/se2_controller.hpp"
#include <cstdlib>
#include <iostream>

using namespace g1_se2;
static void require(bool ok,const char *reason) {if(!ok){std::cerr<<reason<<'\n';std::exit(1);}}

int main() {
  DistanceGrid map;require(map.assign(240,240,-12,-12,.1,std::vector<float>(240*240,20)),"map");
  SearchConfig planner;ControllerConfig config;config.radius=planner.clearance;
  for(const Pose goal:{Pose{4,0,0},Pose{0,4,0},Pose{-4,0,0}}) {
    const auto path=searchForward(map,{0,0,0},goal,planner);
    std::cout<<"planner goal="<<goal.x<<","<<goal.y<<" valid="<<path.valid<<" reason="<<path.reason
      <<" samples="<<path.poses.size()<<" expanded="<<path.expanded<<'\n';
    require(path.valid,"planner fixture must produce a path within its real budget");
    std::vector<double> arc(path.poses.size(),0);
    for(std::size_t i=1;i<arc.size();++i)arc[i]=arc[i-1]+distance(path.poses[i-1],path.poses[i]);
    const int ticks=static_cast<int>((arc.back()/.8+6)*100);
    for(int mode=0;mode<2;++mode) {
      // sampled_path uses independent pose/twist inputs obtained by resampling
      // actual searchForward output. nominal_response additionally checks this
      // controller on its own response equations; neither is physical evidence.
      ResponseController controller(config);require(controller.setPath(1,path.poses,goal),"path interface");
      State state;std::vector<IssuedCommand> history;std::vector<double> timings;
      int failed=0,inserted_zero=0,starts=0,stops=0;Command last;
      double yaw_delta=0,last_progress=0,max_path_error=0;bool terminal=false;
      for(int k=0;k<ticks;++k) {
        const double now=1+k*.01;
        if(mode==0) {
          const double s=std::min(arc.back(),k*.008);
          auto it=std::upper_bound(arc.begin(),arc.end(),s);
          const auto end=std::min(arc.size()-1,static_cast<std::size_t>(it-arc.begin()));
          const auto begin=end?end-1:0;
          const double length=std::max(1e-10,arc[end]-arc[begin]);
          state.pose=interpolate(path.poses[begin],path.poses[end],std::clamp((s-arc[begin])/length,0.0,1.0));
          state.velocity={s<arc.back()?.8:0,0,s<arc.back()?wrap(path.poses[end].yaw-path.poses[begin].yaw)*.8/length:0};
          if(k*.008>arc.back()+2.4)state.pose.yaw=goal.yaw;
        }
        if(k%10==0)require(controller.setPath(1,path.poses,goal),"heartbeat");
        const auto result=controller.solve(state,map,now,history);
        timings.push_back(result.elapsed_ms);terminal=result.terminal;
        if(!result.feasible) {
          if(failed<3)std::cerr<<"infeasible goal="<<goal.x<<","<<goal.y<<" mode="<<mode<<" tick="<<k<<" reason="<<result.reason<<'\n';
          ++failed;
        }
        const Command command=result.feasible?result.command:Command{};
        if(command.forward==0&&!result.terminal)++inserted_zero;
        if(command.forward>0&&last.forward==0)++starts;
        if(command.forward==0&&last.forward>0)++stops;
        yaw_delta=std::max(yaw_delta,std::abs(command.yaw-last.yaw));last=command;
        require(result.progress+1e-9>=last_progress,"pipeline progress cannot rewind");last_progress=result.progress;
        history.push_back({now,command});if(history.size()>110)history.erase(history.begin());
        if(mode==1)state=controller.advanceResponse(state,command,.01);
        double error=1e9;for(const auto &p:path.poses)error=std::min(error,distance(p,state.pose));
        max_path_error=std::max(max_path_error,error);
      }
      std::sort(timings.begin(),timings.end());
      std::cout<<"{\"goal_x\":"<<goal.x<<",\"goal_y\":"<<goal.y<<",\"input_mode\":\""
        <<(mode?"nominal_response":"sampled_planner_path")<<"\",\"calls\":"<<ticks
        <<",\"failed\":"<<failed<<",\"moving_zero_insertions\":"<<inserted_zero
        <<",\"starts\":"<<starts<<",\"stops\":"<<stops<<",\"max_yaw_delta_rad_s\":"<<yaw_delta
        <<",\"terminal\":"<<(terminal?"true":"false")<<",\"endpoint_error_m\":"<<distance(state.pose,goal)
        <<",\"max_path_error_m\":"<<max_path_error<<",\"p99_ms\":"<<timings[static_cast<std::size_t>(.99*(ticks-1))]
        <<",\"max_ms\":"<<timings.back()<<"}\n";
      require(failed==0&&inserted_zero==0,"planner-controller sequence has no infeasible or spurious zero cycle");
      require(starts==1&&stops==1&&terminal,"planner-controller sequence stops once in terminal mode");
      require(yaw_delta<=.006+1e-8,"command slew on actual planner paths");
      require(distance(state.pose,goal)<config.stop_radius,"planner-controller nominal endpoint");
    }
  }
  std::cout<<"SE2 planner-controller pipeline checks passed\n";
}
