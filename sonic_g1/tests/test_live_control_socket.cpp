#include "robomimic/control_socket.h"
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <filesystem>
#include <iostream>

namespace {
using namespace rm;

void check(bool ok, const std::string& why) { if (!ok) throw std::runtime_error(why); }

void checkStationaryPose() {
    StationaryPalmPose servo;
    auto state = [&] { return std::string(servo.state()); };
    check(state()=="inactive" && !servo.positionLimited(), "unexpected initial pose diagnostics");
    ThreePoint sent, measured;
    const Eigen::Vector3d goal(.45,.03,.2);
    const Eigen::Quaterniond attitude=Eigen::Quaterniond::Identity();
    sent.p[0]=goal;
    measured.p[0]=goal-Eigen::Vector3d(.03,0,0);
    measured.q[0]=Eigen::AngleAxisd(-.10,Eigen::Vector3d::UnitZ());
    std::uint32_t tick=0xfffffff0u;
    double time=1.;
    auto sample=[&](std::optional<std::uint32_t> source) {
        Eigen::Vector3d next=goal;
        Eigen::Quaterniond q=attitude;
        servo.adjust(next,q,sent,measured,0,.001,source,time);
        sent.p[0]=next; sent.q[0]=q;
        time+=.02;
    };
    for (int i=0;i<35;++i) sample(tick);
    check((sent.p[0]-goal).norm()==0, "duplicate measurements armed the pose trim");
    for (int i=0;i<11;++i) sample(++tick);
    check((sent.p[0]-goal).norm()==0, "trim armed before a settled approach");
    check(state()=="waiting_for_settle" && !servo.positionLimited(), "waiting pose reported active trim");
    sample(++tick);
    check(state()=="correcting" && !servo.positionLimited(), "initial correction reported limited");
    for (int i=0;i<300;++i) sample(++tick);
    check(std::abs(sent.p[0].x()-goal.x()-.010)<1e-8 &&
          std::abs(sent.q[0].angularDistance(attitude)-.065)<1e-8,
          "blocked position or orientation accumulated extra reference travel");
    check(servo.positionLimited(), "blocked explicit position correction omitted its limit");
    measured.p[0].x()+=.003;
    for(int i=0;i<40;++i) sample(tick-2);
    for(int i=0;i<40;++i) sample(std::nullopt);
    check(std::abs(sent.p[0].x()-goal.x()-.010)<1e-8,
          "regressive or missing ticks progressed a static pose");
    for (int i=0;i<25;++i) sample(++tick);
    check(sent.p[0].x()>goal.x()+.012,"measured progress failed to unlock the improving axis");
    measured.p[0].x()=goal.x()-.06;
    sample(++tick);
    check((sent.p[0]-goal).norm()==0 && sent.q[0].angularDistance(attitude)==0,
          "deteriorating pose did not withdraw trim");
    check(state()=="withdrawn" && !servo.positionLimited(), "withdrawal retained old limit");
    measured.p[0].x()=goal.x()-.01;
    for (int i=0;i<30;++i) sample(++tick);
    check((sent.p[0]-goal).norm()==0, "same failed goal automatically restarted trim");

    // A stationary wall on any axis earns no further trim, even while an
    // orthogonal axis makes measured progress. Release discards both trims.
    for (int axis=0; axis<3; ++axis) {
        servo.reset();
        sent.p[0]=goal; sent.q[0]=attitude;
        const Eigen::Vector3d normal=Eigen::Vector3d::Unit(axis);
        const Eigen::Vector3d tangent=Eigen::Vector3d::Unit((axis+1)%3);
        measured.p[0]=goal-.020*normal-.020*tangent;
        measured.q[0]=Eigen::AngleAxisd(-.10,normal);
        for (int i=0; i<200; ++i) sample(++tick);
        for (int i=0; i<60; ++i) {
            if (i%10==0) measured.p[0]+=.002*tangent;
            sample(++tick);
        }
        check(std::abs((sent.p[0]-goal).dot(normal)-.010)<1e-8 &&
              std::abs(sent.q[0].angularDistance(attitude)-.065)<1e-8,
              "tangential motion rearmed a blocked axis");
        servo.reset();
        check(state()=="inactive" && !servo.positionLimited(), "reset retained pose diagnostics");
        measured.p[0]=goal-.08*normal;
        for (int i=0;i<30;++i) sample(++tick);
        check((sent.p[0]-goal).norm()==0 && sent.q[0].angularDistance(attitude)==0,
              "released trim affected a new distant target");
    }
}

void checkPalmReference() {
    PalmPositionReference servo;
    const Eigen::Vector3d goal(.25,-.18,.1);
    const Eigen::Quaterniond attitude=Eigen::Quaterniond::Identity();
    Eigen::Quaterniond nominal;
    Eigen::Vector3d sent=Eigen::Vector3d::Zero();
    const Eigen::Vector3d blocked=sent;
    for (std::uint32_t tick=0; tick<200; ++tick) {
        sent+=servo.advance(goal,blocked,attitude,tick,sent,nominal);
        check(servo.advance(goal,blocked,attitude,tick,sent,nominal).norm()<1e-10,
              "integrated the same feedback sample twice");
    }
    check(sent.norm()<=.025001 && sent.norm()>.024, "blocked arm accumulated unobserved reference travel");
    const auto resumed=servo.advance(goal,.5*goal,attitude,201,sent,nominal);
    check(resumed.dot(goal)>0, "measured progress did not restore reference authority");
    const auto retarget=servo.advance(-goal,blocked,attitude,202,sent,nominal);
    check(retarget.dot(goal)<0, "replacement target retained old correction direction");
    // Tangential oscillation and micron-scale retargets do not authorize
    // additional forward travel into a fixed surface.
    servo.reset();
    sent.setZero();
    for (int i=0; i<600; ++i) {
        Eigen::Vector3d target(.2, i%2 ? .000002 : 0., 0.);
        Eigen::Vector3d fixedNormal(0., (i/12)%2 ? .002 : -.002, 0.);
        sent+=servo.advance(target,fixedNormal,attitude,i,sent,nominal);
        check(std::abs(sent.x())<=.025001,"orthogonal jitter renewed blocked normal");
    }
    servo.reset();
    check(servo.advance(goal,blocked,attitude,202,sent,nominal).dot(goal)>0,"reset did not discard old feedback tick");
}

Json request(const std::string& path, const Json& message) {
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    check(fd >= 0, "socket");
    struct Close { int fd; ~Close() { close(fd); } } closeFd{fd};
    timeval timeout{2, 0};
    check(!setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)), "timeout");
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    check(path.size() < sizeof(address.sun_path), "path too long");
    path.copy(address.sun_path, path.size());
    check(!connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)), "connect");
    const auto line = message.dump() + "\n";
    check(send(fd, line.data(), line.size(), MSG_NOSIGNAL) == ssize_t(line.size()), "send");
    std::string answer;
    char buffer[4096];
    while (answer.find('\n') == std::string::npos && answer.size() < 65536) {
        auto count = recv(fd, buffer, sizeof(buffer), 0);
        check(count > 0, "incomplete response");
        answer.append(buffer, static_cast<size_t>(count));
    }
    return Json::parse(answer);
}

void liveSocket(const std::string& path) {
    ControlSocket outlet(path, false);
    auto sample = [&] { return outlet.sample(true, "sonic_planner", "", now()); };
    auto status = [&] { return request(path, {{"op","status"}}); };
    sample();
    auto identity = status();
    check(identity.at("walking_available") && identity.at("qualification") == "sonic_planner",
          "live planner capability");
    auto call = [&](Json message) {
        sample();
        message["boot_id"] = identity.at("boot_id");
        message["motion_epoch"] = identity.at("motion_epoch");
        return request(path, message);
    };
    auto accepted = [](const Json& reply) {
        check(reply.value("accepted", false), "Rejected: " + reply.dump());
    };
    auto refuse = [](const Json& reply, const std::string& reason) {
        check(!reply.value("accepted", false) && reply.value("error","") == reason,
              "Expected " + reason + ", got " + reply.dump());
    };
    Joints q{};
    ThreePoint measured;
    measured.p[0] = Eigen::Vector3d(.2, .2, .1);
    measured.p[1] = Eigen::Vector3d(.2, -.2, .1);
    outlet.feedback(&measured, &q, nullptr, true, now());

    Json left{{"op","arm_move"},{"request_id","left"},{"side","left"},
              {"position_m",{.45,.2,.1}},{"orientation_wxyz",{0.,1.,0.,0.}},
              {"speed_m_s",.6},{"preview",false}};
    auto right = left;
    right["side"] = "right"; right["request_id"] = "right";
    right["position_m"] = {.45,-.2,.1};
    Json velocity{{"op","velocity"},{"vx",.32},{"vy",.24},{"wz",1.},
                  {"source","navigation"},{"lease_ms",200}};

    refuse(request(path, left), "missing_sonic_motion_identity");
    refuse(request(path, {{"op","heartbeat"}}), "missing_sonic_motion_identity");
    auto invalid = left;
    invalid["preview"] = true;
    refuse(call(invalid), "sonic_preview_mode_mismatch");
    invalid = left; invalid["position_m"] = {1.5,0.,0.};
    refuse(call(invalid), "invalid_target_or_speed");
    invalid = left; invalid["orientation_wxyz"] = {0.,0.,0.,0.};
    refuse(call(invalid), "invalid_orientation");
    auto invalidLease = velocity; invalidLease["lease_ms"] = 201;
    refuse(call(invalidLease), "invalid_velocity_or_lease");

    accepted(call(velocity));
    accepted(call(left));
    accepted(call(right));
    accepted(call(left));
    invalid = left; invalid["position_m"] = {.3,.25,.1};
    refuse(call(invalid), "request_id_conflict");
    check(call({{"op","heartbeat"},{"standing_still",false}}).value("walking_available", false),
          "heartbeat failed to advertise walking");
    auto input = sample();
    check(input.targets.has[0] && input.targets.has[1] && input.targets.hasRot[0] &&
          std::abs(input.velocity.x()-.32) < 1e-9 && std::abs(input.velocity.z()-1.) < 1e-9,
          "concurrent walking and independent hand targets");
    check(std::abs(input.targets.speed[0]-.6) < 1e-8, "requested palm speed");

    measured.p[0] = input.targets.target.p[0];
    measured.q[0] = input.targets.target.q[0];
    State sampled;
    sampled.feedbackTick=51;
    sampled.previousCommand.sequence=18;
    sampled.feedbackTime=now();
    sampled.previousCommand.time=sampled.feedbackTime-.02;
    sampled.previousCommand.positionMode=true;
    ArmTrackingTrace trace{input.epoch,input.handRequestIds,input.targets,input.targets.target,sampled,
                           Output{}, {},measured,measured};
    trace.policyFK.p[0].x()+=.03;
    trace.referenceLimited[0]=true;
    trace.poseCorrectionState[0]="correcting";
    trace.previousFK->p[0].x()+=.01;
    outlet.feedback(&measured,&q,nullptr,false,now(),51,&trace);
    const auto compact=status();
    check(compact.at("hands").at("left").at("pose_correction_state")=="correcting" &&
          compact.at("requests").at("left").at("position_reference_limited")==true,
          "explicit correction missing from the normal tool feedback and request record");
    const auto& e=compact.at("hands").at("left").at("tracking_error");
    check(e.at("request_id")=="left" && e.at("feedback_sample_tick")==51 && !compact.contains("arm_trace"),
          "compact decomposition must be bound to this hand request and measured source tick");
    check(std::abs(e.at("goal_minus_policy_fk_m")[0].get<double>()+.03)<1e-8 &&
          std::abs(e.at("policy_fk_minus_measured_m")[0].get<double>()-.03)<1e-8 &&
          std::abs(e.at("previous_command").at("age_ms").get<double>()-20.)<1e-8,
          "decomposition sign or previous write timing");
    const auto debug=call({{"op","status"},{"arm_trace",true}}).at("arm_trace");
    check(debug.at("policy_q_rad").size()==29 && debug.at("previous_command_q_rad").size()==29 &&
          debug.at("hands").at("left").at("request_id")=="left","opt-in joint debug missing");
    auto positionOnly=right;
    positionOnly.erase("orientation_wxyz");
    positionOnly["request_id"]="right-position-only";
    accepted(call(positionOnly));
    check(!status().at("hands").at("right").contains("tracking_error"),"mixed request trace after replacement");
    check(!status().at("hands").at("right").contains("pose_correction_state"),"replaced request retained correction state");
    check(!sample().targets.hasRot[1] && sample().targets.hasRot[0], "position-only inherited the previous attitude");
    right["request_id"]="right-reoriented";
    accepted(call(right));
    check(sample().targets.hasRot[1], "explicit orientation did not resume");
    const double reachedAt = now();
    outlet.feedback(&measured, &q, nullptr, false, reachedAt, 57);
    check(status()["hands"]["right"]["feedback_sample_tick"]==57 &&
          status()["hands"]["right"]["feedback_sample_tick"]==57,"status did not preserve source tick");
    outlet.feedback(&measured, &q, nullptr, false, reachedAt+.31);
    check(status().at("hands").at("left").at("status") == "tracking",
          "missing tick completed dwell on a cached pose");
    for (int i=0; i<=16; ++i)
        outlet.feedback(&measured, &q, nullptr, false, reachedAt+.33+.02*i, 58+i);
    auto hands = status().at("hands");
    check(hands.at("left").at("status") == "reached" && hands.at("right").at("status") == "tracking",
          "arrival requires matching feedback for the requested hand");
    accepted(call({{"op","arm_release"}}));
    input = sample();
    check(input.releasingHands && !input.targets.has[0] && !input.targets.has[1] &&
          input.velocity.x() > 0, "arm release interfered with walking");
    outlet.feedback(&measured, &q, nullptr, true, now());
    check(!sample().releasingHands, "release did not finish");

    auto stop = call({{"op","stop"}});
    accepted(stop);
    refuse(call(velocity), "stale_motion_epoch");
    refuse(call({{"op","heartbeat"}}), "stale_motion_epoch");
    check(!outlet.allowsOutput(input.epoch), "stopped command kept permission to publish");
    identity = status();
    left["request_id"] = "after-stop";
    accepted(call(left));
    accepted(call(velocity));
    const double start = now();
    for (int tick=1; tick<=12; ++tick)
        input = outlet.sample(true, "sonic_planner", "", start+.02*tick);
    check(input.velocity.isZero(0) && !input.targets.has[0] && !outlet.allowsOutput(identity.at("motion_epoch")),
          "expired velocity lease left an old command active");
    check(status().at("hands").at("left").at("reason") == "motion_lease_expired",
          "expired request missing feedback reason");

    identity = status();
    right["request_id"] = "lost-heartbeat";
    accepted(call(right));
    // Keep the control loop live while an unidentified sender tries to renew the hand target.
    for (int tick=0; tick<30; ++tick) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        input = sample();
        refuse(request(path, {{"op","heartbeat"}}), "missing_sonic_motion_identity");
    }
    check(!input.targets.has[1] && status().at("hands").at("right").at("reason") == "motion_lease_expired",
          "unidentified heartbeat renewed a hand target");
}

void arrivalEvidence(const std::string& path) {
    ControlSocket outlet(path, false);
    auto sample = [&] { return outlet.sample(true, "sonic_planner", "", now()); };
    sample();
    auto status = [&] { return request(path, {{"op","status"}}); };
    const auto identity = status();
    auto arm = [&](const std::string& id) {
        sample();
        const auto reply = request(path, {{"op","arm_move"},{"request_id",id},{"side","left"},
                                   {"position_m",{.3,.2,.1}},{"boot_id",identity.at("boot_id")},
                                   {"motion_epoch",identity.at("motion_epoch")}});
        check(reply.value("accepted",false), "fixture rejected "+id);
        return sample();
    };
    auto active = arm("first");
    ThreePoint measured = active.targets.target;
    Joints joints{};
    double stamp = now();
    std::uint32_t tick = 0xfffffff0u;
    auto send = [&](std::optional<std::uint32_t> source, const ArmTrackingTrace* trace=nullptr) {
        outlet.feedback(&measured,&joints,nullptr,false,stamp,source,trace);
        stamp += .02;
    };
    auto is = [&](const char* value, const char* message) {
        check(status().at("hands").at("left").at("status")==value, message);
    };
    send(tick);
    for (int i=0;i<20;++i) send(tick);
    is("tracking", "duplicate ticks completed a hold");
    for (int i=0;i<8;++i) send(++tick);
    send(std::nullopt);
    for (int i=0;i<9;++i) send(++tick);  // Cross UINT32_MAX without breaking sequence.
    is("tracking", "missing tick failed to break an incomplete dwell");
    for (int i=0;i<8;++i) send(++tick);
    is("reached", "forward ticks spanning wrap did not complete a clean hold");
    const auto previous = active;
    active = arm("replacement");
    State state;
    ArmTrackingTrace trace{previous.epoch, previous.handRequestIds, previous.targets, measured,
                           state, Output{}, {}, measured, std::nullopt};
    for (int i=0;i<19;++i) {
        trace.measured.feedbackTime=stamp;
        trace.measured.feedbackTick=++tick;
        send(tick,&trace);
    }
    is("tracking", "old request trace qualified a replacement target");
    for (int i=0;i<12;++i) send(++tick);
    for (int i=0;i<18;++i) send(tick-2+(i%3));
    is("tracking", "regressions lowered the accepted tick watermark");
    for (int i=0;i<12;++i) send(++tick);
    stamp+=.5;
    send(++tick);
    is("tracking", "first sample after a gap completed the old dwell");
    trace.epoch=active.epoch;
    trace.requests=active.handRequestIds;
    trace.requested=active.targets;
    for (int i=0;i<11;++i) {
        trace.measured.feedbackTime=stamp-.25;
        trace.measured.feedbackTick=++tick;
        send(tick,&trace);
    }
    is("tracking", "stale hardware receipt times renewed a dwell");
    measured.p[0].x()=std::numeric_limits<double>::quiet_NaN();
    for (int i=0;i<17;++i) send(++tick);
    is("tracking", "nonfinite palm appeared to be in tolerance");
    measured=active.targets.target;
    for (int i=0;i<17;++i) {
        trace.measured.feedbackTime=stamp;
        trace.measured.feedbackTick=++tick;
        send(tick,&trace);
    }
    is("reached", "replacement did not recover on its own forward traced samples");
}
} // namespace

int main() {
    char root[] = "/tmp/sonic-live-socket-test-XXXXXX";
    if (!mkdtemp(root)) return 2;
    int result = 0;
    try {
        checkPalmReference();
        checkStationaryPose();
        liveSocket(std::string(root) + "/test.sock");
        arrivalEvidence(std::string(root) + "/evidence.sock");
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        result = 1;
    }
    std::filesystem::remove_all(root);
    return result;
}
