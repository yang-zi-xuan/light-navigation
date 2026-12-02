#pragma once

#include "robomimic/planner.h"
#include "robomimic/standing_arm.h"

#include <deque>
#include <optional>

namespace rm {

struct ControlInput {
    std::uint64_t epoch = 0;
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    TargetPacket targets;
};

class ControlSocket {
    struct Hand {
        std::string requestId;
        std::string status = "released";
        double inToleranceSince = 0;
    };

    const std::string path_;
    const bool shadow_;
    const std::optional<StandingArmLimits> standing_;
    std::optional<ThreePoint> standingAnchor_;
    double standingProofTime_ = 0;
    const std::string bootId_;
    int server_ = -1;
    int lock_ = -1;
    bool bound_ = false;
    std::atomic<bool> running_{false};
    std::thread worker_;
    std::mutex mutex_;
    bool ready_ = false;
    std::string mode_ = "starting";
    std::string reason_ = "awaiting_control_loop";
    std::uint64_t epoch_ = 1;
    double tickTime_ = 0;
    double ingressTime_ = 0;
    double velocityDeadline_ = 0;
    std::string source_;
    ControlInput input_;
    std::array<Hand, 2> hands_;
    std::optional<ThreePoint> measured_;
    std::optional<Joints> q_;
    std::optional<PlannerCommand> applied_;
    std::map<std::string, Json> records_;
    std::map<std::string, Json> commands_;
    std::deque<std::string> recordOrder_;

    void serve();
    void close() noexcept;
    Json request(const Json& request, double time);
    Json status(double time) const;
    void setHandStatus(int side, const std::string& status, const std::string& reason);
    void clear(const std::string& reason, bool release);

public:
    ControlSocket(std::string path, bool shadow, std::optional<StandingArmLimits> standing = {});
    ~ControlSocket();
    ControlSocket(const ControlSocket&) = delete;
    ControlSocket& operator=(const ControlSocket&) = delete;

    ControlInput sample(bool ready, const std::string& mode, const std::string& reason, double time);
    bool allowsOutput(std::uint64_t epoch);
    void checkStandingPalms(const ThreePoint& measured, const ThreePoint& predicted);
    void feedback(const ThreePoint* measured, const Joints* q, const PlannerCommand* applied,
                  bool released, double time);
};

}
