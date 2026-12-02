#include "interface/publication_guard.h"
#include <unitree/idl/ros2/String_.hpp>
#include <dds/dds.hpp>
#include <unistd.h>
#include <sys/wait.h>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <thread>

// The fixture advertises String writers on a private topic and loopback domain.
// It never sends data samples or initializes the Unitree channel factory.
namespace {
using Msg = std_msgs::msg::dds_::String_;
struct Endpoint {
    dds::domain::DomainParticipant participant{167};
    dds::pub::Publisher publisher{participant};
    dds::topic::Topic<Msg> topic;
    dds::pub::DataWriter<Msg> writer;
    explicit Endpoint(const std::string& name) : topic(participant, name), writer(publisher, topic) {}
};
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
}

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    const bool initiallyPresent = std::string(argv[1]) == "present";
    const std::string name = "sonic_test_quiet_writer_" + std::to_string(getpid());
    const char config[] =
        "<CycloneDDS><Domain><General><Interfaces><NetworkInterface name='lo'/>"
        "</Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery>"
        "<ParticipantIndex>auto</ParticipantIndex><Peers><Peer address='127.0.0.1'/>"
        "</Peers></Discovery></Domain></CycloneDDS>";
    if (setenv("CYCLONEDDS_URI", config, 1)) return 2;
    int go[2], ready[2];
    if (pipe(go) || pipe(ready)) return 2;
    const pid_t child = fork(); // No DDS entities or threads exist at fork.
    if (child < 0) return 2;
    if (!child) {
        close(go[1]); close(ready[0]);
        char token;
        if (read(go[0], &token, 1) != 1) _exit(0);
        try {
            Endpoint quietPeer(name);
            if (write(ready[1], "R", 1) != 1) _exit(2);
            read(go[0], &token, 1);  // Exit on parent's request or EOF.
        } catch (...) { _exit(2); }
        _exit(0);
    }
    close(go[0]); close(ready[1]);
    signal(SIGPIPE, SIG_IGN);
    auto advertisePeer = [&] {
        char token;
        check(write(go[1], "G", 1) == 1 && read(ready[0], &token, 1) == 1,
              "peer startup failed");
    };
    int result = 0;
    try {
        if (initiallyPresent) advertisePeer();
        Endpoint self(name);
        PublicationGuard guard(self.writer.delegate()->get_ddsc_entity(), name);
        if (!initiallyPresent) {
            guard.waitForDiscovery();
            check(guard.allowWrite(), "failed to recognize own writer");
            advertisePeer();
        }
        bool admitted = false;
        auto until = std::chrono::steady_clock::now() + std::chrono::seconds(8);
        while (!guard.lost() && std::chrono::steady_clock::now() < until) {
            admitted |= guard.allowWrite();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        check(guard.lost(), "quiet writer in another process was not detected");
        check(!initiallyPresent || !admitted, "admitted with a previously advertised writer");
        close(go[1]); go[1] = -1;
        int status;
        check(waitpid(child, &status, 0) == child && WIFEXITED(status) && WEXITSTATUS(status) == 0,
              "peer did not close normally");
        check(!guard.allowWrite(), "lost ownership was not latched");
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        result = 1;
    }
    if (go[1] >= 0) { close(go[1]); waitpid(child, nullptr, 0); }
    close(ready[0]);
    return result;
}
