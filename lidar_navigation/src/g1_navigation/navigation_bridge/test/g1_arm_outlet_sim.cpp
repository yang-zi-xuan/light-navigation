// The arm outlet's real core and wire protocol with a simulated robot: joints
// follow the published command, the official controller is "walking". No DDS, no
// SDK; used by tests of the Python side. One extra operation, "sim", lets a test
// change what the outlet observes.
#include "navigation_bridge/arm_service.hpp"

#include <atomic>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <thread>

using namespace navigation_bridge;
using namespace navigation_bridge::arm;

namespace {
std::atomic<bool> running{true};
void stopHandler(int){running.store(false);}
}

int main(int argc,char **argv) {
  std::string socket_path,model_path,end_effector="rubber_hand";
  double time_scale=1.0;
  for(int i=1;i+1<argc;i+=2) {
    const std::string key(argv[i]),value(argv[i+1]);
    if(key=="--socket")socket_path=value;
    else if(key=="--model")model_path=value;
    else if(key=="--end-effector")end_effector=value;
    else if(key=="--time-scale")time_scale=std::stod(value);
    else {std::cerr<<"unknown option "<<key<<"\n";return 2;}
  }
  if(socket_path.empty()||model_path.empty()||!(time_scale>=1.0)){std::cerr<<"usage: g1_arm_outlet_sim --socket PATH --model MODEL.json [--end-effector NAME] [--time-scale N]\n";return 2;}
  try {
    const Model model=Model::load(model_path,end_effector);
    UnixDatagramReceiver receiver(socket_path);
    std::signal(SIGINT,stopHandler);std::signal(SIGTERM,stopHandler);
    ArmOutletCore core(model);
    std::mutex mutex;
    Feedback feedback;Conditions conditions;
    // Simulated time: every tick advances one control period, however fast it runs.
    std::int64_t now=1000000000LL;
    const std::int64_t period=static_cast<std::int64_t>(1e9/model.control().rate_hz);
    bool follow=true,feedback_alive=true,status_alive=true;
    feedback.seen=true;feedback.stamp_ns=now;
    // Elbows slightly bent, forearms forward: clear of the body.
    feedback.q[6]=0.3;feedback.q[13]=0.3;
    conditions.status_seen=true;conditions.status_ns=now;conditions.flags=Fusion|Ready;
    conditions.sink=static_cast<std::uint8_t>(SinkKind::Loco);
    conditions.controller_state=static_cast<std::uint8_t>(ControllerState::Walking);conditions.fsm_id=500;
    auto extra=[&](const Json::Value &request,Json::Value &reply) {
      if(request["op"].asString()!="sim")return false;
      if(request.isMember("takeover"))conditions.takeover=request["takeover"].asBool();
      if(request.isMember("paused"))conditions.flags=request["paused"].asBool()?(Fusion|Paused):(Fusion|Ready);
      if(request.isMember("walking")) {
        const bool walking=request["walking"].asBool();
        conditions.controller_state=static_cast<std::uint8_t>(walking?ControllerState::Walking:ControllerState::NotWalking);
        conditions.fsm_id=walking?500:1;
      }
      if(request.isMember("sink"))conditions.sink=static_cast<std::uint8_t>(request["sink"].asString()=="loco"?SinkKind::Loco:SinkKind::Stick);
      if(request.isMember("follow"))follow=request["follow"].asBool();
      if(request.isMember("joint_state"))feedback_alive=request["joint_state"].asBool();
      if(request.isMember("outlet_status"))status_alive=request["outlet_status"].asBool();
      if(request["q"].isArray()&&request["q"].size()==static_cast<Json::ArrayIndex>(kJoints))
        for(int i=0;i<kJoints;++i)feedback.q[i]=request["q"][i].asDouble();
      reply["ok"]=true;reply["v"]=1;reply["seq"]=request["seq"];reply["op"]="sim";
      reply["arm"]=core.status(feedback,conditions,now);
      return true;
    };
    const auto real_period=std::chrono::nanoseconds(static_cast<std::int64_t>(period/time_scale));
    auto next=std::chrono::steady_clock::now();
    std::printf("ready\n");std::fflush(stdout);
    while(running.load()) {
      {
        std::lock_guard<std::mutex> guard(mutex);
        now+=period;
        if(feedback_alive)feedback.stamp_ns=now;
        if(status_alive)conditions.status_ns=now;
        const Output output=core.tick(feedback,conditions,now,wallNs());
        if(output.publish&&follow)for(int i=kWaist;i<kJoints;++i)feedback.q[i]=output.q[i];
      }
      next+=real_period;
      const auto wait=std::chrono::duration_cast<std::chrono::milliseconds>(next-std::chrono::steady_clock::now());
      serveRequests(receiver.fd(),static_cast<int>(std::max<long>(0,wait.count())),core,mutex,feedback,conditions,
                    [&now](){return now;},extra);
      std::this_thread::sleep_until(next);
    }
    return 0;
  } catch(const std::exception &error) {
    std::fprintf(stderr,"g1_arm_outlet_sim: %s\n",error.what());
    return 1;
  }
}
