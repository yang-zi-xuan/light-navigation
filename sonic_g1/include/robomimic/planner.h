#pragma once
// SONIC kinematic planner (official planner_sonic.onnx) for the wrist SONIC v1.1 policy.
// Ported from the official gear_sonic_deploy / OnboardMimic planner loop: 10 Hz replanning on a worker
// thread, 30 Hz -> 50 Hz resampling, rebase + 8-frame blend splice, 2-step look-ahead context.
// Frames use motor (MuJoCo qpos) joint order; root pose is in the planner's own world (yaw 0 at start).
#include "robomimic/runtime.h"
#include <atomic>
#include <condition_variable>
#include <thread>

namespace rm {
// Official LocomotionMode ids used here.
enum class PlannerMode : int { Idle = 0, SlowWalk = 1, Walk = 2, Run = 3 };

struct PlannerCommand {
    int mode = 0;
    Eigen::Vector3d move = Eigen::Vector3d::Zero();      // unit movement direction, planner world
    Eigen::Vector3d facing = Eigen::Vector3d::UnitX();    // unit facing direction, planner world
    double speed = -1, height = -1;                       // -1 = mode default
    bool operator==(const PlannerCommand& o) const {
        return mode==o.mode && move==o.move && facing==o.facing && speed==o.speed && height==o.height;
    }
};

class SonicPlanner {
    Json cfg_;
    std::string backend_;
    std::unique_ptr<Session> session_;
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    std::vector<int> qids_;
    std::array<int,4> bodies_{};  // pelvis, left wrist yaw, right wrist yaw, torso

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::thread worker_;
    std::atomic<bool> running_{false};
    Window motion_;               // 50 Hz timeline the policy is tracking
    int frame_ = 0;               // current index in motion_
    Window pending_;              // newest planner output, not yet spliced
    int pendingGen_ = 0;          // motion_ frame where pending_ starts
    bool hasPending_ = false;
    PlannerCommand command_, last_;
    double sinceReplan_ = 0;
    std::string error_;
    std::array<float,4*36> initial_{};

    Window infer(const PlannerCommand& command, const std::array<float,4*36>& context);
    void loop();
    void splice();
public:
    // backend "tensorrt" uses cfg "planner_engine" (FP32, validated by planner_engine_check) when present;
    // otherwise, and for "onnx", CPU ONNX Runtime. The choice is printed at load.
    explicit SonicPlanner(const std::string& config, int threads = 2, const std::string& backend = "onnx");
    const std::string& backend() const { return backend_; }
    ~SonicPlanner();
    // First plan from the measured joints (context root at origin, default height, yaw 0), computed on the
    // worker so the control tick never waits for it; advance() returns an empty window until it is ready.
    void start(const State& state);
    bool ready() const;
    void stop();  // joins the worker (may wait for one inference)
    void halt();  // non-blocking: worker exits after its current inference
    void setCommand(const PlannerCommand& command);
    // Call once per 50 Hz control tick: splice any new plan, advance one frame, return frames at `steps`
    // (empty while the first plan is still running).
    Window advance(const std::vector<int>& steps);
    // FK of one planner frame -> 3-point targets in its root frame.
    ThreePoint threePoint(const Frame& frame);
    std::string error() const;
    const Json& config() const { return cfg_; }
    std::atomic<double> lastInferenceMs{0};
};

// UDP JSON receiver for upper-body targets (for a local application). One datagram per update:
//   {"left":[x,y,z(,qw,qx,qy,qz)], "right":[...], "head":[...], "move":[fwd,left,yaw], "release":true}
// Positions/orientations are in the pelvis (reference root) frame as in ThreePoint; move uses gamepad units
// in [-1,1] and overrides the sticks while fresh. Missing fields keep their previous value.
struct TargetPacket {
    std::array<bool,3> has{false,false,false}, hasRot{false,false,false};
    ThreePoint target;
    std::array<double, 3> speed{};
    bool hasMove = false, release = false;
    double moveStamp = 0;  // receipt time of the last packet carrying "move"
    Eigen::Vector3d move = Eigen::Vector3d::Zero();
    double stamp = 0;
};
class TargetServer {
    int socket_ = -1;
    std::thread worker_;
    std::atomic<bool> running_{false};
    mutable std::mutex mutex_;
    TargetPacket latest_;
public:
    explicit TargetServer(int port);
    ~TargetServer();
    TargetPacket latest() const;
    void discard();
    static TargetPacket parse(const std::string& text, const TargetPacket& previous);
};

// Correct the teleop encoder's requested palm position using measured FK. The
// learned policy continues to produce all motor targets. The caller applies
// the same per-hand reference speed and angular rate limits used for other moves.
class PalmPositionReference {
    bool active_ = false, settled_ = false, limited_ = false;
    Eigen::Vector3d goal_ = Eigen::Vector3d::Zero(), progressRef_ = Eigen::Vector3d::Zero();
    Eigen::Quaterniond attitude_ = Eigen::Quaterniond::Identity();
    Eigen::Vector3d direction_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d progressPose_ = Eigen::Vector3d::Zero();
    std::optional<std::uint32_t> lastTick_;
public:
    void reset() { active_ = limited_ = false; lastTick_.reset(); }
    bool limited() const { return limited_; }
    Eigen::Vector3d advance(const Eigen::Vector3d& goal, const Eigen::Vector3d& measured,
                            const Eigen::Quaterniond& measuredAttitude,
                            std::optional<std::uint32_t> tick, const Eigen::Vector3d& sent,
                            Eigen::Quaterniond& nominalAttitude);
};

// Static trim of an explicit pelvis-frame pose after the nominal rate-limited
// approach. Each axis earns further trim only when its measured error improves.
class StationaryPalmPose {
    struct AxisBudget {
        Eigen::Vector3d best, anchor = Eigen::Vector3d::Zero(), offset = Eigen::Vector3d::Zero();
        bool limited = false;
        void integrate(const Eigen::Vector3d& error, const Eigen::Vector3d& increment,
                       double progress, double travel, double maxNorm);
    };
    bool armed_ = false, holding_ = false, withdrawn_ = false;
    unsigned nearSamples_ = 0;
    double entryDistance_ = 0, entryAngle_ = 0, lastTime_ = 0;
    Eigen::Vector3d goal_;
    Eigen::Quaterniond attitude_;
    AxisBudget position_, rotation_;
    std::optional<std::uint32_t> lastTick_;
public:
    void reset() { armed_ = holding_ = false; lastTick_.reset(); }
    const char* state() const;
    bool positionLimited() const { return holding_ && !withdrawn_ && position_.limited; }
    void adjust(Eigen::Vector3d& desired, Eigen::Quaterniond& orientation,
                const ThreePoint& sent, const ThreePoint& measured, int side,
                double step, std::optional<std::uint32_t> tick, double sampleTime);
};

// Per-tick glue shared by the controller and the offline sim check: sticks/UDP move -> planner command,
// planner window -> wrist SONIC, UDP targets -> rate-limited VR 3-point teleop (planner arms otherwise).
class PlannerDriver {
    SonicPlanner& planner_;
    Policy& sonic_;
    double facing_ = 0, initialYaw_ = 0, lastVelocityTick_ = 0;
    bool wasMoving_ = false;
    int waiting_ = 0;
    bool teleop_ = false;
    ThreePoint sent_;
    std::array<PalmPositionReference,2> palms_;
    const std::array<bool,2> feedbackEnabled_;
    std::array<StationaryPalmPose,2> poses_;
    const std::array<bool,2> poseFeedbackEnabled_;
    PlannerCommand applied_;
    void track(const State& state, const PlannerCommand& command, const TargetPacket* packet, bool stationary, Output& output);
public:
    PlannerDriver(SonicPlanner& planner, Policy& sonic);
    void start(const State& state, const Output& current);
    // `stick` = (fwd, left, yaw) in [-1, 1]; `packet` = latest targets (nullptr = none since entry).
    void tick(const State& state, const Eigen::Vector3d& stick, const TargetPacket* packet, Output& output);
    void tickVelocity(const State& state, const Eigen::Vector3d& velocity, double time,
                      const TargetPacket* packet, Output& output);
    bool teleop() const { return teleop_; }
    std::array<bool,2> palmReferenceLimited() const {
        return {palms_[0].limited() || poses_[0].positionLimited(),
                palms_[1].limited() || poses_[1].positionLimited()};
    }
    std::array<const char*,2> palmPoseCorrectionState() const { return {poses_[0].state(), poses_[1].state()}; }
    const ThreePoint& sent() const { return sent_; }
    const PlannerCommand& applied() const { return applied_; }
};
}
