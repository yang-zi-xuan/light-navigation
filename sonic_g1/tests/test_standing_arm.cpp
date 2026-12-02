#include "robomimic/control_socket.h"
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <filesystem>
#include <fstream>
#include <iostream>

namespace {
using namespace rm;

void check(bool ok, const std::string& why) { if (!ok) throw std::runtime_error(why); }

template<class Operation>
void mustThrow(Operation op, const std::string& detail) {
    try { op(); } catch (const std::exception& e) {
        check(std::string(e.what()).find(detail) != std::string::npos, e.what());
        return;
    }
    throw std::runtime_error("Expected refusal: " + detail);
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

void recordAndJointLimits(const std::string& root, const std::string& config, const std::string& model) {
    const auto recordPath = root + "/invalid.json";
    auto load = [&] { loadStandingArmLimits(recordPath, config, model, "inspire_dfq", "onnx"); };
    mustThrow(load, "missing");
    // An explicitly invalid fixture can never authorize the motor executable.
    std::ofstream(recordPath) << Json{{"robot_serial","not-a-robot"},{"scope","invalid"}}.dump();
    mustThrow(load, "does not match");

    auto names = readJson(config + "/planner.json").at("motor_names");
    ArmJointLimits guard(model, "inspire_dfq", names);
    auto fixed = readJson(config + "/fixedpose.json").at("default_angles").get<Joints>();
    guard.check(fixed, fixed);
    // The shared DFQ model places these poses in lower_body/other_arm and torso/head/chest_devices.
    Joints hanging{}, acrossChest{};
    hanging[18] = hanging[25] = 1.35f;
    acrossChest[17] = -1.3f;
    acrossChest[18] = -.6f;
    guard.check(hanging, acrossChest);
    guard.check(acrossChest, hanging);
    // This sweep intersects a navigation keep-out volume while staying within SONIC's joint limits.
    Joints start{};
    start[15] = start[22] = .35f;
    start[16] = .18f;
    start[23] = -.18f;
    auto other = start;
    std::array<float, 7> alternate{-2.6f, .9f, -2.5f, .4f, 1.7f, .5f, -.9f};
    std::copy(alternate.begin(), alternate.end(), other.begin() + 15);
    guard.check(start, start);
    guard.check(other, other);
    guard.check(start, other);
    other[18] = 6;
    mustThrow([&] { guard.check(fixed, other); }, "limit");
    mustThrow([&] { guard.check(other, fixed); }, "limit");
    std::swap(names[15], names[16]);
    mustThrow([&] { ArmJointLimits invalid(model, "inspire_dfq", names); }, "order");
}

void standingSocket(const std::string& path, const StandingArmLimits& limits) {
    // This socket is fed artificial state directly. No hardware I/O exists in this test.
    ControlSocket outlet(path, false, limits);
    ThreePoint hands;
    hands.p[0] = Eigen::Vector3d(.20, .20, .1);
    hands.p[1] = Eigen::Vector3d(.20, -.20, .1);
    Joints q{};
    auto sample = [&] { return outlet.sample(true, "sonic_planner", "", now()); };
    auto feedback = [&] { outlet.feedback(&hands, &q, nullptr, true, now()); };
    sample();
    auto status = [&] { return request(path, {{"op","status"}}); };
    auto identity = status();
    check(identity.at("qualification") == "standing_defaults" &&
          identity.at("standing_envelope").at("source") == "builtin", "standing profile source");
    auto call = [&](Json msg) {
        sample();
        msg["boot_id"] = identity.at("boot_id");
        msg["motion_epoch"] = identity.at("motion_epoch");
        return request(path, msg);
    };
    auto accepted = [](const Json& reply) {
        check(reply.value("accepted", false), "Rejected: " + reply.dump());
    };
    auto refused = [](const Json& reply, const std::string& reason) {
        check(!reply.value("accepted", false) && reply.value("error","") == reason,
              "Expected " + reason + ", got " + reply.dump());
    };
    auto heartbeat = [&] {
        auto reply = call({{"op","heartbeat"},{"standing_still",true}});
        check(reply.value("ok", false), "heartbeat");
    };
    sample(); feedback();
    check(!status().at("walking_available").get<bool>(), "advertised walking");
    Json move{{"op","arm_move"},{"request_id","left"},{"side","left"},
              {"position_m",{.24,.2,.1}},{"speed_m_s",.04},{"preview",false}};
    refused(request(path, move), "missing_sonic_motion_identity");
    refused(request(path, {{"op","heartbeat"},{"standing_still",true}}), "missing_sonic_motion_identity");
    refused(call(move), "stationary_odometry_unconfirmed");
    heartbeat(); sample(); feedback();
    auto candidate = move;
    candidate["speed_m_s"] = .041;
    refused(call(candidate), "outside_standing_palm_envelope");
    candidate = move; candidate["position_m"] = {.251,.2,.1};
    refused(call(candidate), "outside_standing_palm_envelope");
    candidate = move; candidate["orientation_wxyz"] = {0.,1.,0.,0.};
    refused(call(candidate), "outside_standing_palm_orientation");
    candidate = move; candidate["preview"] = true;
    refused(call(candidate), "sonic_preview_mode_mismatch");
    Json velocity{{"op","velocity"},{"vx",0.},{"vy",0.},{"wz",0.},
                  {"source","navigation"},{"lease_ms",150}};
    for (auto axis : {"vx", "vy", "wz"}) {
        auto moving = velocity;
        moving[axis] = .001;
        refused(call(moving), "sonic_stationary_arms_only");
    }
    accepted(call(velocity));
    accepted(call(move));
    auto command = sample();
    check(command.targets.has[0] && !command.targets.has[1] && command.velocity.isZero(0),
          "single hand affected another target");
    check(std::abs(command.targets.speed[0] - .04) < 1e-8, "requested hand speed");
    auto right = move;
    right["side"] = "right"; right["position_m"] = {.24,-.2,.1}; right["request_id"] = "right";
    refused(call(right), "standing_single_hand_only");
    auto outside = hands;
    outside.p[0].x() += .08;
    mustThrow([&] { outlet.checkStandingPalms(hands, outside); }, "standing reach");
    mustThrow([&] { outlet.checkStandingPalms(outside, hands); }, "standing reach");

    hands.p[0].x() = .24;
    feedback();
    accepted(call({{"op","stop"}}));
    auto stopped = status();
    check(stopped.at("motion_epoch") != identity.at("motion_epoch"), "stop did not invalidate epoch");
    refused(call(move), "stale_motion_epoch");
    identity = stopped;
    heartbeat(); sample(); feedback();
    auto after = move;
    after["request_id"] = "after-stop";
    // Another +4 cm relative to the measured hand exceeds the original 5 cm limit.
    after["position_m"] = {.28,.2,.1};
    refused(call(after), "outside_standing_palm_envelope");
    check(!sample().targets.has[0], "refused target still active");
    accepted(call(right));
    call({{"op","heartbeat"},{"standing_still",false}});
    check(!sample().targets.has[1] && status().at("motion_epoch") != identity.at("motion_epoch"),
          "loss of stationary proof left an active target");
}
} // namespace

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    char root[] = "/tmp/sonic-standing-test-XXXXXX";
    if (!mkdtemp(root)) return 2;
    int result = 0;
    try {
        recordAndJointLimits(root, argv[1], argv[2]);
        auto limits = loadStandingArmLimits("", argv[1], argv[2], "inspire_dfq", "onnx");
        check(!limits.fromSiteRecord && !limits.simultaneous && limits.radius == .05 &&
              limits.speed == .04 && limits.rotation == .10 && limits.positionTolerance == .005 &&
              limits.orientationTolerance == .04, "unexpected default standing limits");
        standingSocket(std::string(root) + "/test.sock", limits);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        result = 1;
    }
    std::filesystem::remove_all(root);
    return result;
}
