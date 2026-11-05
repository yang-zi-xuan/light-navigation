#include "mpc_tracking/se2_controller.hpp"
#include <iostream>
#include <iomanip>
#include <cstdlib>

using namespace g1_se2;
static void require(bool value,const char *message) {
  if(!value){std::cerr<<message<<'\n';std::exit(1);}
}
static DistanceGrid emptyMap() {
  DistanceGrid grid;require(grid.assign(600,600,-30,-30,0.1,
    std::vector<float>(360000,std::numeric_limits<float>::infinity())),"map setup");return grid;
}
static std::vector<Pose> straight(double length=8) {
  std::vector<Pose> path;for(double x=0;x<=length+1e-9;x+=0.05)path.push_back({x,0,0});return path;
}
static std::vector<Pose> arc(double radius=2,double angle=pi/2) {
  std::vector<Pose> path;for(double a=0;a<=angle;a+=0.02)path.push_back({radius*std::sin(a),radius*(1-std::cos(a)),a});
  path.push_back({radius*std::sin(angle),radius*(1-std::cos(angle)),angle});return path;
}
int main() {
  ControllerConfig config;auto map=emptyMap();ResponseController controller(config);
  bool invalid_dt_rejected=false;
  try {auto bad=config;bad.dt=10000;ResponseController invalid(bad);}
  catch(const std::invalid_argument &){invalid_dt_rejected=true;}
  require(invalid_dt_rejected,"unbounded prediction dt rejected before solving");
  require(!controller.solve({},map,1,{}).feasible,"missing path must fail");
  require(controller.setPath(1,straight(),{8,0,0}),"valid path");
  auto r=controller.solve({},map,1,{});
  require(r.feasible&&r.command.forward>=0.8&&std::abs(r.command.yaw)<1e-9,"straight command");
  require(r.cost<=r.seed_cost+1e-9,"optimization must not worsen same objective");
  require(r.evaluations<=29,"bounded search candidate count");
  State initial{{0,0,0},{0,0.1,0}};
  auto future=controller.advanceResponse(initial,{0.8,0.4},0.1);
  require(future.velocity.forward>0&&future.velocity.forward<0.8,"nominal response finite acceleration");
  require(future.velocity.lateral<0.1&&future.velocity.lateral>0,"lateral response decays");
  require(future.velocity.yaw<=0.06+1e-12,"equivalent yaw acceleration bound");

  // The first command obeys measured position even when age prediction crosses
  // the stopping boundary. Subsequent rollout states may enter terminal mode.
  ResponseController near(config);near.setPath(1,straight(1),{1,0,pi/2});
  Pose measured{0.59,0,0};State predicted{{0.61,0,0},{0.8,0,0}};
  r=near.solve(predicted,map,1,{},&measured);
  require(r.feasible&&r.command.forward==0.8&&!r.terminal,"measured stop boundary");
  measured.x=0.61;r=near.solve(predicted,map,1.01,{},&measured);
  require(r.feasible&&r.command.forward==0&&r.terminal&&r.command.yaw>0,"terminal turn");
  r=near.solve({{0.5,0,0},{}},map,1.02,{});
  require(r.feasible&&r.command.forward==0&&r.terminal,"terminal latch survives position jitter");
  near.setPath(2,straight(3),{3,0,0});r=near.solve({},map,2,{});
  require(r.feasible&&!r.terminal&&r.command.forward==0.8,"new goal clears terminal latch");
  near.invalidate();require(!near.solve({},map,2,{}).feasible,"planner invalidation stops");
  ResponseController heartbeat(config);auto geometry=straight();heartbeat.setPath(7,geometry,{8,0,0});
  geometry[4].y=0.1;
  require(!heartbeat.setPath(7,geometry,{8,0,0})&&!heartbeat.hasPath(),"same ID geometry mutation invalidates path");
  require(!heartbeat.setPath(7,geometry,{8,0,0})&&!heartbeat.hasPath(),"repeated same ID mutation remains invalid");
  require(heartbeat.setPath(8,geometry,{8,0,0}),"strictly new identity can resume");

  ControllerConfig delayed=config;delayed.delay=0.15;ResponseController delay(delayed);
  delay.setPath(1,straight(),{8,0,0});
  require(delay.solve({},map,1,{}).reason=="delay_history_unavailable","delay needs real published history");
  require(delay.solve({},map,1,{{0.8,{0,0}},{0.9,{0,0}}}).feasible,"delayed response uses history");
  const auto delayed_result=delay.solve({},map,1.01,{{0.8,{0,0}},{0.9,{0,0}}});
  require(delayed_result.prediction[1].x==0 && delayed_result.prediction[2].x>0,
    "fractional delay starts inside second prediction interval");
  require(delay.solve({},map,1,{{0.8,{0,0}},{1.1,{0,0}}}).reason=="invalid_command_history","future history rejected");

  // A wall across the whole forward reachable set invalidates every seed.
  DistanceGrid wall;std::vector<float> distances(600*600);
  for(int y=0;y<600;++y)for(int x=0;x<600;++x)distances[y*600+x]=std::abs(-30+(x+0.5)*0.1-0.7);
  wall.assign(600,600,-30,-30,0.1,distances);
  ResponseController blocked(config);blocked.setPath(1,straight(),{8,0,0});
  r=blocked.solve({},wall,1,{});require(!r.feasible&&r.command.forward==0,"wall must stop infeasible rollout");
  State invalid;invalid.velocity.forward=std::numeric_limits<double>::quiet_NaN();
  require(controller.solve(invalid,map,1,{}).reason=="invalid_state","NaN state stops");
  ControllerConfig tiny=config;tiny.budget_ms=1e-9;ResponseController timeout(tiny);
  timeout.setPath(1,straight(),{8,0,0});r=timeout.solve({},map,1,{});
  require(!r.feasible && r.budget_exhausted && r.command.forward==0,"budget without feasible seed stops");

  // Nominal-model playback is an offline numerical check, not a robot simulator
  // or evidence of physical RL performance. Exercise repeated 100 Hz solves.
  for(int scenario=0;scenario<3;++scenario) {
    ResponseController playback(config);const auto path=scenario?arc(2,scenario==1?pi/2:pi):straight();auto active_path=path;
    std::uint64_t plan_id=1;playback.setPath(plan_id,path,path.back());
    State state;std::vector<IssuedCommand> history;std::vector<double> times;
    int failed=0,evaluations=0,improvements=0,budget=0,moving_zeros=0,starts=0,stops=0;
    double max_side=0,last_progress=0,max_yaw_delta=0;Command last_command;
    for(int k=0;k<1200;++k) {
      if(k==500) {
        // Replan the same geometry from the measured local pose, as the planner
        // does. A same-id heartbeat and an accepted new plan must not inject zero.
        auto nearest=std::min_element(path.begin(),path.end(),[&](const Pose &a,const Pose &b){
          return distance(a,state.pose)<distance(b,state.pose);});
        active_path.assign(nearest,path.end());active_path.insert(active_path.begin(),state.pose);
        ++plan_id;playback.setPath(plan_id,active_path,path.back());last_progress=0;
      } else if(k%10==0)playback.setPath(plan_id,active_path,path.back());
      const double now=1+k*0.01;r=playback.solve(state,map,now,history);
      times.push_back(r.elapsed_ms);evaluations+=r.evaluations;improvements+=r.improvements;budget+=r.budget_exhausted;
      if(!r.feasible)++failed;
      else {
        require(r.command.forward==0||r.command.forward>=config.min_forward-1e-10,"hard minimum");
        require(std::abs(r.command.yaw)<=config.max_yaw+1e-10,"yaw interface bound");
        require(r.cost<=r.seed_cost+1e-9,"same objective monotonicity");
        require(r.progress+1e-9>=last_progress,"monotonic local progress");last_progress=r.progress;
      }
      const Command cmd=r.feasible?r.command:Command{};history.push_back({now,cmd});
      if(!r.terminal && cmd.forward==0)++moving_zeros;
      if(last_command.forward==0&&cmd.forward>0)++starts;
      if(last_command.forward>0&&cmd.forward==0)++stops;
      max_yaw_delta=std::max(max_yaw_delta,std::abs(cmd.yaw-last_command.yaw));last_command=cmd;
      if(history.size()>110)history.erase(history.begin());
      state=playback.advanceResponse(state,cmd,0.01);max_side=std::max(max_side,std::abs(state.velocity.lateral));
    }
    std::sort(times.begin(),times.end());auto quantile=[&](double q){return times[static_cast<std::size_t>(q*(times.size()-1))];};
    std::cout<<std::setprecision(6)<<"{\"scenario\":\""<<(scenario==0?"straight":scenario==1?"quarter_turn":"half_turn")
      <<"\",\"calls\":"<<times.size()<<",\"failed\":"<<failed<<",\"p50_ms\":"<<quantile(.5)
      <<",\"p95_ms\":"<<quantile(.95)<<",\"p99_ms\":"<<quantile(.99)<<",\"max_ms\":"<<times.back()
      <<",\"evaluations\":"<<evaluations<<",\"improvements\":"<<improvements<<",\"budget_exhausted\":"<<budget
      <<",\"endpoint_error_m\":"<<distance(state.pose,path.back())<<",\"max_lateral_mps\":"<<max_side
      <<",\"moving_zero_insertions\":"<<moving_zeros<<",\"starts\":"<<starts<<",\"stops\":"<<stops
      <<",\"max_yaw_command_delta_rad_s\":"<<max_yaw_delta<<"}\n";
    require(failed==0,"nominal playback has infeasible cycles");
    require(moving_zeros==0&&starts==1&&stops==1,"unnecessary stop/start insertion");
    require(max_yaw_delta<=config.max_yaw_command_rate*0.01+1e-8,"100 Hz yaw command slew");
    require(distance(state.pose,path.back())<0.5,"nominal playback reaches stopping region");
  }
  std::cout<<"SE2 controller checks passed\n";
}
