#include "interface/IOSDK.h"
#include "robomimic/runtime.h"
#include "common/robomimic_buttons.h"
#include <cstring>
#include <cmath>

namespace {
uint32_t crc(const void* memory,size_t words) {
    uint32_t result=0xffffffff;
    auto* bytes=static_cast<const unsigned char*>(memory);
    for(size_t i=0;i<words;++i) {
        uint32_t word;std::memcpy(&word,bytes+i*4,4);
        for(int bit=31;bit>=0;--bit) {
            bool top=result&0x80000000;result<<=1;if(top)result^=0x04c11db7;
            if(word&(uint32_t(1)<<bit))result^=0x04c11db7;
        }
    }
    return result;
}
bool passive(const LowlevelCmd& cmd) {
    for(const auto& c:cmd.motorCmd)if(c.Kp!=0 || c.tau!=0)return false;
    return true;
}
}
IOSDK::IOSDK() {
    using namespace unitree::robot;
    publisher_=ChannelFactory::Instance()->CreateSendChannel<unitree_hg::msg::dds_::LowCmd_>("rt/lowcmd");
    subscriber_=std::make_shared<ChannelSubscriber<unitree_hg::msg::dds_::LowState_>>("rt/lowstate");
    subscriber_->InitChannel([this](const void* p){receive(p);},1);
    writer_=std::thread([this]{write();});
}
IOSDK::~IOSDK() {
    LowlevelCmd damping;for(auto& c:damping.motorCmd)c.Kd=8;
    sendCmd(&damping);std::this_thread::sleep_for(std::chrono::milliseconds(30));
    stop_=true;if(writer_.joinable())writer_.join();subscriber_->CloseChannel();
}
void IOSDK::recvState(LowlevelState* state) {
    std::lock_guard<std::mutex> lock(mutex_);*state=state_;
    if(guard_.tripped || emergency_)state->userCmd=UserCommand::PASSIVE;
    state_.userCmd=UserCommand::NONE;
}
void IOSDK::sendCmd(const LowlevelCmd* command) {
    std::lock_guard<std::mutex> lock(mutex_);
    bool isPassive=passive(*command);
    for(const auto& c:command->motorCmd)if(!std::isfinite(c.q)||!std::isfinite(c.dq)||!std::isfinite(c.tau)||!std::isfinite(c.Kp)||!std::isfinite(c.Kd)||c.Kp<0||c.Kd<0) {guard_.tripped=true;return;}
    // A late policy result cannot clear a watchdog trip. The FSM must acknowledge damping.
    if(!guard_.accept(isPassive,emergency_))return;
    command_=*command;commandTime_=rm::now();
}
void IOSDK::receive(const void* message) {
    const auto& msg=*static_cast<const unitree_hg::msg::dds_::LowState_*>(message);
    if(msg.crc()!=crc(&msg,(sizeof(msg)/4)-1))return;
    std::lock_guard<std::mutex> lock(mutex_);
    if(gotTick_ && msg.tick()==lastTick_)return;
    gotTick_=true;lastTick_=msg.tick();state_.feedbackTick=lastTick_;
    state_.previousCommand=lastWrite_;
    for(int k=0;k<29;++k){state_.motorState[k].q=msg.motor_state()[k].q();state_.motorState[k].dq=msg.motor_state()[k].dq();
        state_.motorState[k].tauEst=msg.motor_state()[k].tau_est();
        state_.motorState[k].temperature=std::max(msg.motor_state()[k].temperature()[0],msg.motor_state()[k].temperature()[1]);
        state_.motorState[k].voltage=msg.motor_state()[k].vol();}
    std::copy(msg.imu_state().quaternion().begin(),msg.imu_state().quaternion().end(),state_.imu.quaternion);
    std::copy(msg.imu_state().gyroscope().begin(),msg.imu_state().gyroscope().end(),state_.imu.gyroscope);
    std::copy(msg.imu_state().accelerometer().begin(),msg.imu_state().accelerometer().end(),state_.imu.accelerometer);
    machine_=msg.mode_machine();state_.receivedTime=rm::now();
    std::memcpy(remote_.buff,msg.wireless_remote().data(),40);const auto& r=remote_.RF_RX;
    uint16_t keys=r.btn.value;
    state_.remoteKeys=keys;
    state_.userCmd=roboMimicButtons(keys);
    emergency_=(keys&(1<<6))!=0;
    if(emergency_)guard_.tripped=true;
    // Convert stick axes to forward, left and counterclockwise yaw.
    state_.userValue.ly=r.ly;state_.userValue.lx=-r.lx;state_.userValue.rx=-r.rx;
}
void IOSDK::write() {
    auto next=std::chrono::steady_clock::now();
    while(!stop_) {
        unitree_hg::msg::dds_::LowCmd_ msg{};
        bool valid=false;
        {
            std::lock_guard<std::mutex> lock(mutex_);double time=rm::now();valid=state_.receivedTime>0;
            guard_.observe(time,state_.receivedTime,commandTime_,emergency_);
            msg.mode_pr()=0;msg.mode_machine()=machine_;
            for(int k=0;k<29;++k) {
                auto& dest=msg.motor_cmd()[k];const auto& c=command_.motorCmd[k];dest.mode()=1;
                if(guard_.tripped || emergency_) {dest.q()=0;dest.dq()=0;dest.kp()=0;dest.kd()=8;dest.tau()=0;}
                else {dest.q()=c.q;dest.dq()=c.dq;dest.kp()=c.Kp;dest.kd()=c.Kd;dest.tau()=c.tau;}
            }
        }
        if (valid) {
            msg.crc()=crc(&msg,(sizeof(msg)/4)-1);
            if (publisher_->Write(msg, 0)) {
                std::lock_guard<std::mutex> lock(mutex_);
                ++lastWrite_.sequence;
                lastWrite_.time=rm::now();
                lastWrite_.positionMode=true;
                for (int j=0;j<29;++j) {
                    lastWrite_.q[j]=msg.motor_cmd()[j].q();
                    if (msg.motor_cmd()[j].kp()<=0) lastWrite_.positionMode=false;
                }
            }
        }
        next+=std::chrono::milliseconds(2);
        if(next<std::chrono::steady_clock::now())next=std::chrono::steady_clock::now();
        std::this_thread::sleep_until(next);
    }
}
