#include "robomimic/control_socket.h"
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <filesystem>
#include <iostream>

namespace {
using namespace rm;

void check(bool ok, const std::string& why) { if (!ok) throw std::runtime_error(why); }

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
    const double reachedAt = now();
    outlet.feedback(&measured, &q, nullptr, false, reachedAt);
    outlet.feedback(&measured, &q, nullptr, false, reachedAt+.31);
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
} // namespace

int main() {
    char root[] = "/tmp/sonic-live-socket-test-XXXXXX";
    if (!mkdtemp(root)) return 2;
    int result = 0;
    try {
        liveSocket(std::string(root) + "/test.sock");
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        result = 1;
    }
    std::filesystem::remove_all(root);
    return result;
}
