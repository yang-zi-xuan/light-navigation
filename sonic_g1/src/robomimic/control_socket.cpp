#include "robomimic/control_socket.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace rm {
namespace {

constexpr std::array<const char*, 2> sides{"left", "right"};
constexpr int messageLimit = 4096;
constexpr int recordLimit = 16;
constexpr double ingressTimeout = .5;
constexpr double controlTimeout = .1;
constexpr double poseDistanceTolerance = .005;
constexpr double poseAngleTolerance = .04;
constexpr double poseDwellTime = .3;

Json failed(const std::string& error) {
    return {{"ok", false}, {"error", error}};
}

std::array<double, 3> xyz(const Eigen::Vector3d& position) {
    return {position.x(), position.y(), position.z()};
}

Json pose(const ThreePoint& points, int side) {
    const auto& q = points.q[side];
    return {{"frame_id", "pelvis"}, {"reference_point", "sonic_palm"},
            {"position_m", xyz(points.p[side])},
            {"orientation_wxyz", std::array<double, 4>{q.w(), q.x(), q.y(), q.z()}}};
}

bool waitFd(int fd, short events, double deadline) {
    while (now() < deadline) {
        pollfd watch{fd, events, 0};
        int result = ::poll(&watch, 1, std::max(1, static_cast<int>((deadline-now())*1000)));
        if (result > 0) return (watch.revents & events) != 0;
        if (result < 0 && errno != EINTR) return false;
    }
    return false;
}

}  // namespace

ControlSocket::ControlSocket(std::string path, bool shadow)
    : path_(std::move(path)), shadow_(shadow),
      bootId_(std::to_string(::getpid()) + "-" + std::to_string(static_cast<int64_t>(now()*1e9))) {
    sockaddr_un addr{};
    require(!path_.empty() && path_.front() == '/' && path_.size() < sizeof(addr.sun_path),
            "Invalid SONIC control socket path");
    try {
        const auto lockPath = path_ + ".lock";
        lock_ = ::open(lockPath.c_str(), O_CREAT | O_CLOEXEC | O_NOFOLLOW | O_RDWR, 0600);
        require(lock_ >= 0 && ::flock(lock_, LOCK_EX | LOCK_NB) == 0, "SONIC control socket is already owned");
        addr.sun_family = AF_UNIX;
        std::memcpy(addr.sun_path, path_.c_str(), path_.size() + 1);
        struct stat st{};
        if (::lstat(path_.c_str(), &st) == 0) {
            require(S_ISSOCK(st.st_mode) && st.st_uid == ::getuid(), "Unsafe SONIC socket path");
            const int probe = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
            require(probe >= 0, "Cannot check existing SONIC socket");
            const int outcome = ::connect(probe, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
            const int error = errno;
            ::close(probe);
            require(outcome < 0 && error == ECONNREFUSED, "Existing SONIC socket is active");
            require(::unlink(path_.c_str()) == 0, "Cannot remove stale SONIC control socket");
        } else {
            require(errno == ENOENT, "Cannot inspect SONIC control socket");
        }
        server_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        require(server_ >= 0, "Cannot create SONIC control socket");
        require(::bind(server_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0,
                "Cannot bind SONIC control socket");
        bound_ = true;
        require(::chmod(path_.c_str(), 0600) == 0 && ::listen(server_, 8) == 0,
                "Cannot listen on SONIC control socket");
        running_ = true;
        worker_ = std::thread([this] { serve(); });
    } catch (...) {
        close();
        throw;
    }
}

ControlSocket::~ControlSocket() { close(); }

void ControlSocket::close() noexcept {
    running_ = false;
    if (worker_.joinable()) worker_.join();
    if (server_ >= 0) ::close(server_);
    if (bound_) ::unlink(path_.c_str());
    if (lock_ >= 0) ::close(lock_);
}

void ControlSocket::serve() {
    while (running_) {
        if (!waitFd(server_, POLLIN, now() + .02)) continue;
        int client = ::accept4(server_, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
        if (client < 0) continue;
        ucred peer{};
        socklen_t size = sizeof(peer);
        if (::getsockopt(client, SOL_SOCKET, SO_PEERCRED, &peer, &size) != 0 || peer.uid != ::getuid()) {
            ::close(client);
            continue;
        }
        std::string message;
        const double deadline = now() + .04;
        char buffer[512];
        while (message.size() < messageLimit && message.find('\n') == std::string::npos &&
               waitFd(client, POLLIN, deadline)) {
            auto count = ::recv(client, buffer, sizeof(buffer), 0);
            if (count <= 0) break;
            message.append(buffer, static_cast<std::size_t>(count));
        }
        Json reply;
        try {
            const auto end = message.find('\n');
            require(end != std::string::npos && end < messageLimit, "invalid_request_frame");
            auto body = Json::parse(message.begin(), message.begin() + end);
            require(body.is_object(), "invalid_request");
            std::lock_guard<std::mutex> lock(mutex_);
            reply = request(body, now());
        } catch (const std::exception&) {
            reply = failed("invalid_request");
        }
        const std::string response = reply.dump() + '\n';
        std::size_t offset = 0;
        const double writeDeadline = now() + .04;
        while (offset < response.size() && waitFd(client, POLLOUT, writeDeadline)) {
            const auto count = ::send(client, response.data() + offset, response.size() - offset, MSG_NOSIGNAL);
            if (count <= 0) break;
            offset += static_cast<std::size_t>(count);
        }
        ::close(client);
    }
}

void ControlSocket::setHandStatus(int side, const std::string& value, const std::string& reason) {
    auto& hand = hands_[side];
    hand.status = value;
    if (!hand.requestId.empty()) {
        auto& record = records_.at(hand.requestId);
        record["status"] = value;
        record["reason"] = reason;
    }
}

void ControlSocket::clear(const std::string& reason, bool release) {
    input_.velocity.setZero();
    velocityDeadline_ = 0;
    source_.clear();
    input_.targets = {};
    ++epoch_;
    for (int side = 0; side < 2; ++side) {
        auto& hand = hands_[side];
        hand.inToleranceSince = 0;
        if (hand.status == "released" || hand.status == "aborted") continue;
        setHandStatus(side, release ? "releasing" : "aborted", reason);
    }
}

Json ControlSocket::status(double time, bool includeTrace) const {
    const bool live = time-tickTime_ <= controlTimeout;
    Json hands = Json::object();
    for (int side = 0; side < 2; ++side) {
        const auto& hand = hands_[side];
        Json data{{"request_id", hand.requestId}, {"status", hand.status},
                  {"feedback_source", live && measured_ ? (shadow_ ? "synthetic" : "joint_fk") : "unavailable"}};
        if (live && measured_) {
            data["measured_pose"] = pose(*measured_, side);
            if (feedbackTick_) data["feedback_sample_tick"] = *feedbackTick_;
        }
        if (live && measured_ && feedbackTick_ && armTrace_ && armTrace_->epoch==epoch_ &&
            armTrace_->requested.has[side] && armTrace_->requests[side]==hand.requestId) {
            const auto& t=*armTrace_;
            if (t.requested.hasRot[side]) data["pose_correction_state"]=t.poseCorrectionState[side];
            const auto& goal=t.requested.target.p[side];
            const auto& policy=t.policyFK.p[side];
            const auto& actual=measured_->p[side];
            Json error{{"frame_id","pelvis"},{"feedback_sample_tick",*feedbackTick_},{"request_id",hand.requestId},
                       {"goal_minus_policy_fk_m",xyz(goal-policy)},{"goal_minus_policy_fk_norm_m",(goal-policy).norm()},
                       {"policy_fk_minus_measured_m",xyz(policy-actual)},{"policy_fk_minus_measured_norm_m",(policy-actual).norm()}};
            if (t.previousFK) {
                const auto& prev=t.previousFK->p[side];
                const auto& cmd=t.measured.previousCommand;
                error["previous_command"]={{"basis",shadow_?"previous_shadow_step":"dds_write_before_lowstate"},
                    {"sequence",cmd.sequence},{"age_ms",1000*(t.measured.feedbackTime-cmd.time)},
                    {"goal_minus_fk_m",xyz(goal-prev)},{"goal_minus_fk_norm_m",(goal-prev).norm()},
                    {"fk_minus_measured_m",xyz(prev-actual)},{"fk_minus_measured_norm_m",(prev-actual).norm()}};
            }
            data["tracking_error"]=std::move(error);
        }
        if (!hand.requestId.empty()) {
            const auto& record = records_.at(hand.requestId);
            for (const char* field : {"position_error_m", "orientation_error_rad", "reason"})
                if (record.contains(field)) data[field] = record.at(field);
        }
        hands[sides[side]] = std::move(data);
    }
    Json result{{"ok", true}, {"ready", ready_ && live}, {"shadow", shadow_},
                {"qualification", shadow_ ? "shadow_only" : "sonic_planner"},
                {"walking_available", true},
                {"motion_epoch", epoch_}, {"boot_id", bootId_},
                {"manual_latched", reason_ == "manual_takeover"}, {"mode", mode_},
                {"reason", live ? reason_ : "control_loop_stale"},
                {"velocity_requested", xyz(input_.velocity)}, {"hands", hands}, {"requests", records_}};
    if (live && q_) result["q_rad"] = *q_;
    if (includeTrace && live && measured_ && armTrace_ && armTrace_->epoch==epoch_) {
        const auto& t=*armTrace_;
        Json arms=Json::object();
        for (int side=0; side<2; ++side) {
            if (!t.requested.has[side] || t.requests[side]!=hands_[side].requestId) continue;
            Json arm{{"request_id",t.requests[side]},{"goal_m",xyz(t.requested.target.p[side])},
                     {"orientation_requested",t.requested.hasRot[side]},
                     {"encoder_reference",pose(t.encoderReference,side)},
                     {"measured_pose",pose(*measured_,side)},{"position_reference_limited",t.referenceLimited[side]}};
            if (t.requested.hasRot[side]) arm["goal_orientation_wxyz"]=pose(t.requested.target,side)["orientation_wxyz"];
            arms[sides[side]]=std::move(arm);
        }
        if (!arms.empty()) {
            Json trace{{"frame_id","pelvis"},{"hands",std::move(arms)},{"q_rad",t.measured.q},
                       {"dq_rad_s",t.measured.dq},{"policy_q_rad",t.policyOutput.q},
                       {"policy_kp",t.policyOutput.kp},{"policy_kd",t.policyOutput.kd}};
            if (t.previousFK) trace["previous_command_q_rad"]=t.measured.previousCommand.q;
            if (t.measured.measuredTorque) trace["tau_est_nm"]=*t.measured.measuredTorque;
            if (feedbackTick_) trace["feedback_sample_tick"]=*feedbackTick_;
            result["arm_trace"]=std::move(trace);
        }
    }
    if (live && applied_) {
        result["planner_input"] = {{"mode", applied_->mode}, {"target_vel", applied_->speed},
                                   {"movement_direction", xyz(applied_->move)},
                                   {"facing_direction", xyz(applied_->facing)}};
    }
    return result;
}

Json ControlSocket::request(const Json& message, double time) {
    const auto op = message.value("op", std::string{});
    if (op == "status") return status(time,message.value("arm_trace",false));
    if (op == "stop") {
        clear("stop_requested", true);
        return {{"ok", true}, {"accepted", true}, {"motion_epoch", epoch_}};
    }
    if (!shadow_ && (op == "arm_move" || op == "arm_release" || op == "velocity" || op == "heartbeat") &&
        (!message.contains("boot_id") || !message.contains("motion_epoch")))
        return failed("missing_sonic_motion_identity");
    if (message.contains("boot_id") &&
        (!message["boot_id"].is_string() || message["boot_id"].get<std::string>() != bootId_))
        return failed("stale_sonic_boot_id");
    if (message.contains("motion_epoch") &&
        (!message["motion_epoch"].is_number_unsigned() || message["motion_epoch"].get<std::uint64_t>() != epoch_))
        return failed("stale_motion_epoch");
    if (op == "heartbeat") {
        ingressTime_ = time;
        const bool live = time-tickTime_ <= controlTimeout;
        return {{"ok", true}, {"motion_epoch", epoch_}, {"boot_id", bootId_},
                {"ready", ready_ && live}, {"shadow", shadow_},
                {"walking_available", true},
                {"manual_latched", reason_ == "manual_takeover"},
                {"reason", live ? reason_ : "control_loop_stale"}};
    }
    if (op == "arm_cancel") {
        const auto id = message.at("request_id").get<std::string>();
        for (int side = 0; side < 2; ++side) {
            if (hands_[side].requestId == id && input_.targets.has[side]) {
                input_.targets.has[side] = false;
                input_.targets.hasRot[side] = false;
                setHandStatus(side, "aborted", "owner_disconnected");
                return {{"ok", true}, {"accepted", true}, {"cancelled", true}};
            }
        }
        return {{"ok", true}, {"accepted", true}, {"cancelled", false}};
    }
    if (!ready_ || time-tickTime_ > controlTimeout) return failed("sonic_not_ready");
    if ((op == "arm_move" || op == "arm_release") && message.contains("preview") &&
        (!message["preview"].is_boolean() || message["preview"].get<bool>() != shadow_))
        return failed("sonic_preview_mode_mismatch");
    if (op == "velocity") {
        const auto source = message.value("source", std::string{});
        const auto lease = message.at("lease_ms").get<int>();
        const Eigen::Vector3d velocity(message.at("vx").get<double>(), message.at("vy").get<double>(),
                                       message.at("wz").get<double>());
        if ((source != "navigation" && source != "direct") || !message.at("lease_ms").is_number_integer() ||
            !velocity.allFinite() || lease <= 0 || lease > 200 || velocity.head<2>().norm() > .8 ||
            std::abs(velocity.z()) > 1.) return failed("invalid_velocity_or_lease");
        if (!source_.empty() && source_ != source && time < velocityDeadline_ &&
            input_.velocity.squaredNorm() > 0) return failed("velocity_source_busy");
        input_.velocity = velocity;
        velocityDeadline_ = time + lease / 1000.;
        source_ = source;
        ingressTime_ = time;
        return {{"ok", true}, {"accepted", true}, {"motion_epoch", epoch_}};
    }
    if (op == "arm_release") {
        input_.targets = {};
        for (int side = 0; side < 2; ++side) {
            if (hands_[side].status == "tracking" || hands_[side].status == "reached")
                setHandStatus(side, "releasing", "release_requested");
        }
        Json receipt{{"ok", true}, {"accepted", true}, {"motion_epoch", epoch_}};
        if (message.contains("request_id") && message["request_id"].is_string())
            receipt["request_id"] = message["request_id"];
        return receipt;
    }
    if (op != "arm_move") return failed("unknown_operation");

    const auto sideName = message.at("side").get<std::string>();
    if (sideName != "left" && sideName != "right") return failed("invalid_hand_side");
    const int side = sideName == "left" ? 0 : 1;
    const auto id = message.at("request_id").get<std::string>();
    if (id.empty() || id.size() > 128) return failed("invalid_request_id");
    auto command = message;
    command.erase("motion_epoch");
    command.erase("boot_id");
    if (commands_.count(id)) {
        if (commands_.at(id) != command) return failed("request_id_conflict");
        return {{"ok", true}, {"accepted", true}, {"request_id", id},
                {"status", records_.at(id).at("status")}, {"motion_epoch", epoch_}};
    }

    const auto position = message.at("position_m").get<std::vector<double>>();
    if (position.size() != 3) return failed("invalid_position");
    const Eigen::Vector3d goal(position[0], position[1], position[2]);
    const double speed = message.value("speed_m_s", .6);
    if (!goal.allFinite() || goal.norm() >= 1.5 || !std::isfinite(speed) || speed <= 0 || speed > .6)
        return failed("invalid_target_or_speed");
    auto& targets = input_.targets;
    auto orientation = targets.target.q[side];
    bool hasOrientation = false;
    if (message.contains("orientation_wxyz")) {
        const auto values = message["orientation_wxyz"].get<std::vector<double>>();
        if (values.size() != 4) return failed("invalid_orientation");
        const Eigen::Quaterniond q(values[0], values[1], values[2], values[3]);
        if (!q.coeffs().allFinite() || !std::isfinite(q.norm()) || q.norm() <= .5)
            return failed("invalid_orientation");
        orientation = q.normalized();
        hasOrientation = true;
    }
    const auto previous = hands_[side].status;
    if (previous == "tracking" || previous == "reached" || previous == "releasing")
        setHandStatus(side, "aborted", "superseded");
    hands_[side] = Hand{id, "tracking", time};
    targets.target.p[side] = goal;
    targets.target.q[side] = orientation;
    targets.has[side] = true;
    targets.hasRot[side] = hasOrientation;
    targets.speed[side] = speed;
    ingressTime_ = time;
    records_[id] = {{"request_id", id}, {"side", sideName}, {"status", "tracking"}, {"reason", ""}};
    commands_[id] = command;
    recordOrder_.push_back(id);
    while (recordOrder_.size() > recordLimit) {
        const auto stale = std::find_if(recordOrder_.begin(), recordOrder_.end(), [this](const std::string& key) {
            return key != hands_[0].requestId && key != hands_[1].requestId;
        });
        records_.erase(*stale);
        commands_.erase(*stale);
        recordOrder_.erase(stale);
    }
    return {{"ok", true}, {"accepted", true}, {"request_id", id},
            {"status", "tracking"}, {"motion_epoch", epoch_}};
}

ControlInput ControlSocket::sample(bool ready, const std::string& mode, const std::string& reason, double time) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool stale = ready_ && time-tickTime_ > controlTimeout;
    if (ready_ && (!ready || stale)) clear(stale ? "control_loop_stale" : reason, false);
    ready_ = ready;
    mode_ = mode;
    reason_ = reason;
    tickTime_ = time;
    if (!ready) return {};
    const bool hasHands = input_.targets.has[0] || input_.targets.has[1];
    if ((input_.velocity.squaredNorm() > 0 && time >= velocityDeadline_) ||
        (hasHands && time-ingressTime_ >= ingressTimeout)) {
        clear("motion_lease_expired", false);
        reason_ = "motion_lease_expired";
    }
    input_.epoch = epoch_;
    for(int side=0; side<2; ++side) input_.handRequestIds[side]=hands_[side].requestId;
    input_.releasingHands = hands_[0].status == "releasing" || hands_[1].status == "releasing";
    return input_;
}

bool ControlSocket::allowsOutput(std::uint64_t epoch) {
    std::lock_guard<std::mutex> lock(mutex_);
    return epoch == 0 || epoch == epoch_;
}

void ControlSocket::feedback(const ThreePoint* measured, const Joints* q, const PlannerCommand* applied,
                             bool released, double time, std::optional<std::uint32_t> feedbackTick,
                             const ArmTrackingTrace* trace) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(trace) armTrace_=*trace; else armTrace_.reset();
    feedbackTick_ = feedbackTick;
    // Unsigned subtraction recognises wrap. A delayed packet cannot lower the
    // watermark, including across replacement of a request on either hand.
    bool forward = false;
    bool regressed = false;
    if (measured && feedbackTick) {
        const auto delta = *feedbackTick - latestMeasuredTick_.value_or(*feedbackTick);
        regressed = delta >= (std::uint32_t{1} << 31);
        forward = !latestMeasuredTick_ || (delta != 0 && !regressed);
        if (forward) latestMeasuredTick_ = feedbackTick;
        if (regressed) feedbackTick_.reset();
    }
    measured_ = measured ? std::optional<ThreePoint>(*measured) : std::nullopt;
    q_ = q ? std::optional<Joints>(*q) : std::nullopt;
    applied_ = applied ? std::optional<PlannerCommand>(*applied) : std::nullopt;
    for (int side = 0; side < 2; ++side) {
        auto& hand = hands_[side];
        if (hand.status == "releasing" && released) setHandStatus(side, "released", "planner_reference");
        if (!input_.targets.has[side] ||
            (hand.status != "tracking" && hand.status != "reached")) continue;
        const bool linked = !trace || (trace->epoch == epoch_ && trace->requested.has[side] &&
                                       trace->requests[side] == hand.requestId &&
                                       trace->measured.feedbackTick == feedbackTick);
        // With a hardware trace use the LowState receipt time. Without the
        // optional trace, time is the sampling instant supplied by the caller.
        const double stamp = trace ? trace->measured.feedbackTime : time;
        const bool timely = std::isfinite(time) && std::isfinite(stamp) && stamp >= hand.acceptedAt &&
                            stamp >= hand.lastSampleTime && std::abs(time-stamp) <= controlTimeout;
        const bool stalled = !forward && time-hand.lastSampleTime > controlTimeout;
        if (!shadow_ && (!measured || !feedbackTick || regressed || !linked || !timely || stalled)) {
            hand.inToleranceSince = 0;
            if (hand.status == "reached") setHandStatus(side, "tracking", "awaiting_fresh_feedback");
            continue;
        }
        if (!measured || (!shadow_ && (!forward || stamp == hand.lastSampleTime))) continue;
        if (stamp-hand.lastSampleTime > controlTimeout) {
            hand.inToleranceSince = 0;
            if (hand.status == "reached") setHandStatus(side, "tracking", "awaiting_fresh_feedback");
        }
        hand.lastSampleTime = stamp;
        const double distance = (input_.targets.target.p[side]-measured->p[side]).norm();
        const double angle = input_.targets.hasRot[side] ?
            measured->q[side].angularDistance(input_.targets.target.q[side]) : 0;
        auto& record = records_.at(hand.requestId);
        if (feedbackTick) record["feedback_sample_tick"] = *feedbackTick;
        record["position_error_m"] = distance;
        record["position_reference_limited"] = trace && trace->requests[side]==hand.requestId && trace->referenceLimited[side];
        if (input_.targets.hasRot[side]) record["orientation_error_rad"] = angle;
        if (shadow_ || !std::isfinite(distance) || !std::isfinite(angle) ||
            (input_.targets.hasRot[side] && (!measured->q[side].coeffs().allFinite() ||
                                              !(measured->q[side].squaredNorm() > 0))) ||
            distance > poseDistanceTolerance || angle > poseAngleTolerance) {
            hand.inToleranceSince = 0;
            if (hand.status == "reached") setHandStatus(side, "tracking", "outside_measured_tolerance");
        } else if (hand.inToleranceSince == 0) {
            hand.inToleranceSince = stamp;
        } else if (stamp-hand.inToleranceSince >= poseDwellTime) {
            setHandStatus(side, "reached", "measured_joint_fk");
        }
    }
}

}
