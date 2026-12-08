#include "control.hpp"
#include <iostream>

static void testPolicyTorque(const fs::path& root) {
    const auto cfg=resolvePolicyConfig(YAML::LoadFile((root/"instinct_onboard/configs/g1_four_policies.yaml").string()));
    const auto hardware=root/cfg["robot"]["hardware_deploy"].as<std::string>();
    Robot robot(cfg["robot"],YAML::LoadFile(hardware.string()));
    Target previous;
    previous.torque_limit=robot.torque;
    previous.kp.fill(100);
    previous.q.fill(2);
    for(const auto* key:{"X","Y"}) {
        auto slot=cfg["buttons"][key].as<std::string>();
        auto path=root/cfg["policies"][slot]["path"].as<std::string>()/"deploy.yaml";
        Target next=previous;
        next.torque_limit=robot.policyTorqueLimits(YAML::LoadFile(path.string())["joints"]);
        for(float weight:{0.f,0.5f,1.f}) {
            auto target=blend(previous,next,weight);
            auto motor=robot.motorTarget(State{},target);
            for(int i=0;i<29;++i) {
                bool ankle=robot.names[i].find("_ankle_")!=std::string::npos;
                if(ankle)require(robot.torque[i]==35,"Ankle hardware baseline changed");
                float expected=ankle ? 35.f+15.f*weight : robot.torque[i];
                require(target.torque_limit[i]==expected,"Incorrect blended policy torque");
                require(std::abs(100.f*motor.q[robot.motor[i]]*robot.sign[i]-expected)<1e-3,
                        "Motor command uses the wrong torque limit");
            }
        }
    }
}

int main(int argc,char** argv) {
    try {
        if(argc==3&&std::string(argv[1])=="--policy-torque") {
            testPolicyTorque(argv[2]);
            std::cout<<"PASS: X/Y policy torque and blended motor targets\n";
            return 0;
        }
        const int r1=1,l1=2,r2=16,l2=32,b=512,x=1024,y=2048,up=4096;
        const std::vector<std::pair<int,int>> ordinary{{r1,0},{x,1},{y,2},{b,3}};
        const std::vector<std::pair<int,int>> fsq{{l1|x,0},{l1|up,1}};
        auto request=[&](int keys,int previous) {
            bool stop=keys&(l2|r2);
            int scripted=policyRequest(keys,previous,fsq,stop);
            int normal=policyRequest(keys,previous,ordinary,stop||buttonHeld(keys,fsq));
            return std::pair<int,int>{scripted,normal};
        };
        require(request(l1,0)==std::make_pair(-1,-1),"L1 alone must not switch");
        require(request(l1|x,l1)==std::make_pair(0,-1),"L1 then X must recover, not select LSIO");
        require(request(l1|up,l1)==std::make_pair(1,-1),"L1 then up must select stand2lie");
        require(request(l1|x,l1|x)==std::make_pair(-1,-1),"Held chord must not restart");
        require(request(x,l1|x)==std::make_pair(-1,-1),"Releasing L1 must not select LSIO");
        require(request(x,0)==std::make_pair(-1,1),"Fresh X must return to LSIO");
        require(request(l1|x|up,l1)==std::make_pair(0,-1),"Recovery must take precedence");
        for(int stop:{l2,r2})for(int keys:{l1|x,l1|up,r1,x,y,b})
            require(request(keys|stop,0)==std::make_pair(-1,-1),"E-stop must block all switches");
        for(auto entry:ordinary)
            require(request(entry.first,0)==std::make_pair(-1,entry.second),"Existing key changed");
        require(request(l1|x,0)==std::make_pair(0,-1),"Re-entry chord must restart recovery");
        std::cout<<"PASS: FSQ chord priority, edge/release/re-entry behavior, existing buttons and e-stop\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
