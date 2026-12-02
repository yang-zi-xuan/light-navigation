#pragma once
#include "interface/IOInterface.h"
#include "interface/publication_guard.h"
#include "common/gamepad.hpp"
#include "robomimic/runtime.h"
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <atomic>
#include <mutex>
#include <thread>

class IOSDK : public IOInterface {
    unitree::robot::ChannelPtr<unitree_hg::msg::dds_::LowCmd_> publisher_;
    std::unique_ptr<PublicationGuard> publications_;
    unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> subscriber_;
    std::mutex mutex_;
    LowlevelState state_;
    LowlevelCmd command_;
    unitree::common::REMOTE_DATA_RX remote_{};
    uint8_t machine_=0;
    uint32_t lastTick_=0;
    bool gotTick_=false, emergency_=false;
    rm::WriterGuard guard_;
    double commandTime_=0;
    std::atomic<bool> stop_{false};
    std::thread writer_;
    void receive(const void* message);
    void write();
public:
    IOSDK();
    ~IOSDK() override;
    bool writerConflict() const { return publications_->lost(); }
    void recvState(LowlevelState* state) override;
    void sendCmd(const LowlevelCmd* cmd) override;
};
