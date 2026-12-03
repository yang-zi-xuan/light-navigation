#pragma once
#include <cstdint>
#include <optional>
#include "robomimic/previous_command.h"
#include <array>
#include <chrono>
#include <initializer_list>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <mujoco/mujoco.h>

namespace rm {
using Json = nlohmann::json;
using Joints = std::array<float, 29>;

double now();
Json readJson(const std::string& path);
Json readAssetConfig(const std::string& path, std::initializer_list<const char*> assets);
std::string sha256(const std::string& path);
void require(bool condition, const std::string& message);

struct State {
    std::optional<std::uint32_t> feedbackTick;
    Joints q{}, dq{};
    PreviousCommand previousCommand;
    double feedbackTime=0;
    std::optional<Joints> measuredTorque;  // LowState tau_est, when physically observed
    std::array<float, 4> quat{1, 0, 0, 0};
    std::array<float, 3> omega{}, velocity{};
};
struct Output { Joints q{}, kp{}, kd{}; };
struct Frame {
    Joints q{}, dq{};
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
    double stamp = 0;
};
using Window = std::vector<Frame>;

struct ThreePoint {
    // Left palm, right palm and head, each in the planner's reference pelvis frame.
    std::array<Eigen::Vector3d, 3> p{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
    std::array<Eigen::Quaterniond, 3> q{Eigen::Quaterniond::Identity(), Eigen::Quaterniond::Identity(), Eigen::Quaterniond::Identity()};
};

void validate(const State& state);
void validate(const Frame& frame);
struct Tensor {
    std::vector<int64_t> shape;
    std::vector<float> f;
    std::vector<int64_t> i;
    size_t count() const { return f.empty() ? i.size() : f.size(); }
};
class Session {
public:
    std::map<std::string, Tensor> inputs, outputs;
    virtual ~Session() = default;
    virtual void run() = 0;
};
std::unique_ptr<Session> onnxSession(const std::string& path, int threads);
std::unique_ptr<Session> nativeTrtSession(const std::string& path, const std::string& digest, bool graph);
std::unique_ptr<Session> trtSession(const Json& cfg, bool graph);
std::unique_ptr<Session> trtSession(const std::string& engine, const std::string& sourceSha, bool graph);

class Policy {
    std::unique_ptr<Session> decoder_, encoder_;
    std::vector<int> order_, futureSteps_, historyIndices_;
    Joints defaults_{}, scale_{}, kp_{}, kd_{}, action_{};
    std::vector<float> stateHistory_, actionHistory_;
    int historyRows_ = 0, actionRows_ = 0;
    float clip_;
    bool first_ = true;
    Eigen::Matrix3d trackHeading_ = Eigen::Matrix3d::Identity();

    void observations(const State& state, const Window& planned, const ThreePoint* targets);
public:
    Policy(const std::string& config, const std::string& backend, int threads, bool graph);
    void reset(const Output& initial);
    void stepPlanner(const State& state, const Window& planned, const ThreePoint* teleop, Output& output);
    const std::vector<int>& futureSteps() const { return futureSteps_; }
    Output defaultOutput() const;
    double observationMs = 0, inferenceMs = 0;
};

// A late inference result cannot re-arm the independent DDS writer.
struct WriterGuard {
    bool tripped = false;
    void observe(double time, double stateTime, double commandTime, bool emergency) {
        if (emergency || stateTime <= 0 || commandTime <= 0 ||
            time - stateTime > .1 || time - commandTime > .1) tripped = true;
    }
    bool accept(bool damping, bool emergency) {
        if ((tripped || emergency) && !damping) return false;
        if (damping && !emergency) tripped = false;
        return true;
    }
};
}
