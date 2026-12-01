#include "robomimic/runtime.h"
#include <algorithm>
#include <limits>

namespace rm {
namespace {
template<class Values>
void finite(const Values& values) {
    for (auto value : values) require(std::isfinite(value), "Non-finite SONIC input or action");
}

double headingAngle(const Eigen::Matrix3d& rotation) {
    Eigen::Vector2d projection = rotation.block<2, 1>(0, 0);
    if (projection.norm() <= .1)
        projection = rotation.block<2, 1>(0, 2) * (rotation(2, 0) < 0 ? 1. : -1.);
    return std::atan2(projection.y(), projection.x());
}

void pushRow(std::vector<float>& history, const float* row, int width) {
    if (history.size() > static_cast<size_t>(width))
        std::move_backward(history.begin(), history.end()-width, history.end());
    std::copy_n(row, width, history.begin());
}

void rotation6(float* target, const Eigen::Matrix3d& rotation) {
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 2; ++col) target[row*2+col] = rotation(row,col);
}

void validateBindings(const Session& session, size_t input, size_t output) {
    require(session.inputs.size() == 1 && session.outputs.size() == 1 &&
            session.inputs.begin()->second.f.size() == input &&
            session.outputs.begin()->second.f.size() == output, "Invalid Wrist SONIC tensor bindings");
}
}

void validate(const State& s) {
    finite(s.q); finite(s.dq); finite(s.quat); finite(s.omega); finite(s.velocity);
    float norm = 0;
    for (auto value : s.quat) norm += value*value;
    require(norm > 1e-8, "Zero robot quaternion");
}
void validate(const Frame& f) {
    finite(f.q);
    require(f.p.allFinite() && f.rot.coeffs().allFinite() && f.rot.norm() > 1e-8 &&
            std::isfinite(f.stamp), "Invalid planner reference");
}

Policy::Policy(const std::string& path, const std::string& backend, int threads, bool graph) {
    auto cfg = readAssetConfig(path, {"model", "encoder", "engine", "encoder_engine"});
    order_ = cfg.at("order").get<std::vector<int>>();
    auto sorted = order_;
    std::sort(sorted.begin(), sorted.end());
    require(sorted.size() == 29, "Expected 29 joints");
    for (int i = 0; i < 29; ++i) require(sorted[i] == i, "Invalid joint order");

    defaults_ = cfg.at("default").get<Joints>();
    scale_ = cfg.at("scale").get<Joints>();
    kp_ = cfg.at("kp").get<Joints>();
    kd_ = cfg.at("kd").get<Joints>();
    finite(defaults_); finite(scale_); finite(kp_); finite(kd_);
    for (int i = 0; i < 29; ++i) require(kp_[i] >= 0 && kd_[i] >= 0, "Negative PD gain");
    clip_ = cfg.at("clip").is_null() ? std::numeric_limits<float>::infinity() : cfg.at("clip").get<float>();
    require(clip_ > 0, "Invalid action clip");

    futureSteps_ = cfg.at("future_steps").get<std::vector<int>>();
    require(futureSteps_ == std::vector<int>{0,5,10,15,20,25,30,35,40,45}, "Unexpected SONIC future window");
    historyIndices_ = cfg.at("history_steps").get<std::vector<int>>();
    actionRows_ = cfg.at("prev_action_steps").get<int>();
    require(!historyIndices_.empty() && actionRows_ > 0 && actionRows_ <= 32 &&
            64*historyIndices_.size() + 29*static_cast<size_t>(actionRows_) == 930, "Invalid SONIC history");
    for (int index : historyIndices_) require(index >= 0 && index < 32, "History index exceeds bounds");
    historyRows_ = *std::max_element(historyIndices_.begin(), historyIndices_.end()) + 1;
    stateHistory_.resize(historyRows_*64);
    actionHistory_.resize(actionRows_*29);

    require(sha256(cfg.at("model")) == cfg.at("model_sha256"), "Decoder digest mismatch");
    require(sha256(cfg.at("encoder")) == cfg.at("encoder_sha256"), "Encoder digest mismatch");
    if (backend == "tensorrt") {
        decoder_ = trtSession(cfg, graph);
        encoder_ = trtSession(cfg.at("encoder_engine").get<std::string>(), cfg.at("encoder_sha256"), graph);
    } else {
        require(backend == "onnx", "Unknown backend");
        const int sessionThreads = cfg.value("onnx_threads", threads);
        decoder_ = onnxSession(cfg.at("model"), sessionThreads);
        encoder_ = onnxSession(cfg.at("encoder"), sessionThreads);
    }
    validateBindings(*encoder_, 1751, 64);
    validateBindings(*decoder_, 994, 29);
    reset(defaultOutput());
}

Output Policy::defaultOutput() const {
    Output output;
    for (int i = 0; i < 29; ++i) {
        const int motor = order_[i];
        output.q[motor] = defaults_[i];
        output.kp[motor] = kp_[i];
        output.kd[motor] = kd_[i];
    }
    return output;
}

void Policy::reset(const Output&) {
    first_ = true;
    action_.fill(0);
    std::fill(stateHistory_.begin(), stateHistory_.end(), 0);
    std::fill(actionHistory_.begin(), actionHistory_.end(), 0);
    for (auto* session : {encoder_.get(), decoder_.get()})
        std::fill(session->inputs.begin()->second.f.begin(), session->inputs.begin()->second.f.end(), 0);
}

void Policy::observations(const State& s, const Window& planned, const ThreePoint* targets) {
    const Eigen::Matrix3d robot = Eigen::Quaterniond(s.quat[0], s.quat[1], s.quat[2], s.quat[3]).normalized().toRotationMatrix();
    const Eigen::Matrix3d first = planned.front().rot.normalized().toRotationMatrix();
    const Eigen::Matrix3d heading = Eigen::AngleAxisd(headingAngle(robot), Eigen::Vector3d::UnitZ()).toRotationMatrix();

    std::array<float,64> current{};
    for (int k = 0; k < 3; ++k) { current[k] = s.omega[k]; current[3+k] = -robot(2,k); }
    for (int k = 0; k < 29; ++k) {
        current[6+k] = s.q[order_[k]] - defaults_[k];
        current[35+k] = s.dq[order_[k]];
    }
    if (first_) {
        trackHeading_ = Eigen::AngleAxisd(headingAngle(robot)-headingAngle(first), Eigen::Vector3d::UnitZ()).toRotationMatrix();
        for (int i = 0; i < historyRows_; ++i) std::copy_n(current.begin(), 64, stateHistory_.begin()+i*64);
        for (int i = 0; i < actionRows_; ++i) std::copy_n(action_.begin(), 29, actionHistory_.begin()+i*29);
        first_ = false;
    }
    pushRow(stateHistory_, current.data(), 64);
    pushRow(actionHistory_, action_.data(), 29);

    auto& encoder = encoder_->inputs.begin()->second.f;
    std::fill(encoder.begin(), encoder.end(), 0);
    const Eigen::Matrix3d aligned = heading.transpose()*trackHeading_;
    if (targets) {
        constexpr int lower[] = {0,3,6,9,13,17,1,4,7,10,14,18};
        encoder[0] = 1;
        rotation6(encoder.data()+644, aligned*first);
        for (size_t i = 0; i < planned.size(); ++i) {
            for (int k = 0; k < 12; ++k) {
                const int motor = order_[lower[k]];
                encoder[650+12*i+k] = planned[i].q[motor];
                encoder[770+12*i+k] = planned[i].dq[motor];
            }
        }
        for (int k = 0; k < 3; ++k) {
            require(targets->p[k].allFinite() && targets->q[k].coeffs().allFinite(), "Invalid three-point target");
            for (int d = 0; d < 3; ++d) encoder[890+3*k+d] = targets->p[k][d];
            const auto& q = targets->q[k];
            encoder[899+4*k] = q.w();
            encoder[900+4*k] = q.x();
            encoder[901+4*k] = q.y();
            encoder[902+4*k] = q.z();
        }
    } else {
        for (size_t i = 0; i < planned.size(); ++i) {
            for (int k = 0; k < 29; ++k) {
                encoder[4+29*i+k] = planned[i].q[order_[k]];
                encoder[294+29*i+k] = planned[i].dq[order_[k]];
            }
            rotation6(encoder.data()+584+6*i, aligned*planned[i].rot.normalized().toRotationMatrix());
        }
    }

    auto output = decoder_->inputs.begin()->second.f.begin()+64;
    const auto appendHistory = [&](int offset, int width) {
        for (int index : historyIndices_) output = std::copy_n(stateHistory_.begin()+index*64+offset, width, output);
    };
    appendHistory(0, 3);
    appendHistory(6, 29);
    appendHistory(35, 29);
    for (int row = actionRows_-1; row >= 0; --row) output = std::copy_n(actionHistory_.begin()+row*29, 29, output);
    appendHistory(3, 3);
}

void Policy::stepPlanner(const State& s, const Window& planned, const ThreePoint* teleop, Output& output) {
    validate(s);
    require(planned.size() == futureSteps_.size(), "Missing planner frames");
    for (const auto& frame : planned) validate(frame);
    const double started = now();
    observations(s, planned, teleop);
    const double ready = now();
    observationMs = (ready-started)*1000;

    encoder_->run();
    const auto& token = encoder_->outputs.begin()->second.f;
    std::copy(token.begin(), token.end(), decoder_->inputs.begin()->second.f.begin());
    decoder_->run();
    inferenceMs = (now()-ready)*1000;
    const auto& actions = decoder_->outputs.begin()->second.f;
    finite(actions);
    output = defaultOutput();
    for (int i = 0; i < 29; ++i) {
        action_[i] = std::clamp(actions[i], -clip_, clip_);
        output.q[order_[i]] += action_[i]*scale_[i];
    }
    finite(output.q);
}
}
