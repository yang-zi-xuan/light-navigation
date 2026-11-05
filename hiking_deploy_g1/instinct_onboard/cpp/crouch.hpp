#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

struct CrouchPosture {
    double duration,elapsed=0;
    int direction=0;
    std::array<float,2> command{};
    explicit CrouchPosture(double seconds):duration(seconds) {
        if(!std::isfinite(duration)||duration<=0)throw std::runtime_error("Crouch ramp duration must be positive");
    }
    void reset() {elapsed=0;direction=0;command.fill(0);}
    bool upright() const {return direction==0 && command[0]==0;}
    std::array<float,2> step(bool down,double dt) {
        if(direction==0) {
            if(down && command[0]==0)direction=1;
            else if(!down && command[0]==1)direction=-1;
            else return command;
            elapsed=0;
        }
        elapsed=std::min(duration,elapsed+dt);
        if(duration-elapsed<1e-9)elapsed=duration;
        double phase=elapsed/duration,smooth=phase*phase*(3-2*phase);
        command={float(direction>0?smooth:1-smooth),float(direction*6*phase*(1-phase)/duration)};
        if(elapsed==duration)direction=0;
        return command;
    }
};

inline std::array<float,3> limitPostureVelocity(const std::array<float,3>& command,float posture,float speed,float yaw) {
    std::array<float,3> low{std::clamp(command[0],0.f,speed),0,std::clamp(command[2],-yaw,yaw)},result;
    for(int i=0;i<3;++i)result[i]=command[i]+posture*(low[i]-command[i]);
    return result;
}
