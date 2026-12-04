#pragma once

#include "robomimic/planner.h"

#include <deque>
#include <optional>

namespace rm {

struct ControlInput {
    std::uint64_t epoch = 0;
    bool releasingHands = false;
    std::array<std::string,2> handRequestIds;
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    TargetPacket targets;
};

// One coherent read-only sample of the FK and policy tick. Serialize only on
// explicit request; it holds the sampled command identity across replacements.
struct ArmTrackingTrace {
    std::uint64_t epoch;
    std::array<std::string,2> requests;
    TargetPacket requested;
    ThreePoint encoderReference;
    State measured;
    Output policyOutput;
    std::array<bool,2> referenceLimited;
    ThreePoint policyFK;
    std::optional<ThreePoint> previousFK;
    std::array<const char*,2> poseCorrectionState{"inactive", "inactive"};
};
class ControlSocket {
    struct Hand {
        std::string requestId;
        std::string status = "released";
        double acceptedAt = 0;
        double inToleranceSince = 0;
        double lastSampleTime = 0;
    };

    const std::string path_;
    const bool shadow_;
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
    std::optional<std::uint32_t> feedbackTick_;
    std::optional<std::uint32_t> latestMeasuredTick_;
    std::optional<Joints> q_;
    std::optional<ArmTrackingTrace> armTrace_;
    std::optional<PlannerCommand> applied_;
    std::map<std::string, Json> records_;
    std::map<std::string, Json> commands_;
    std::deque<std::string> recordOrder_;

    void serve();
    void close() noexcept;
    Json request(const Json& request, double time);
    Json status(double time, bool includeTrace=false) const;
    void setHandStatus(int side, const std::string& status, const std::string& reason);
    void clear(const std::string& reason, bool release);

public:
    ControlSocket(std::string path, bool shadow);
    ~ControlSocket();
    ControlSocket(const ControlSocket&) = delete;
    ControlSocket& operator=(const ControlSocket&) = delete;

    ControlInput sample(bool ready, const std::string& mode, const std::string& reason, double time);
    bool allowsOutput(std::uint64_t epoch);
    void feedback(const ThreePoint* measured, const Joints* q, const PlannerCommand* applied,
                  bool released, double time, std::optional<std::uint32_t> feedbackTick=std::nullopt,
                  const ArmTrackingTrace* trace=nullptr);
};

}
