// Arm outlet: takes the G1's arms and waist from the official controller through
// rt/arm_sdk, executes joint trajectories it has checked itself, and hands the
// arms back. Pure Unitree SDK2, no ROS. All decisions are in arm_outlet_core.hpp.
#include "navigation_bridge/arm_service.hpp"
#include "navigation_bridge/manual_gate.hpp"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <thread>

#include <unitree/idl/go2/WirelessController_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

using unitree::robot::ChannelFactory;
using unitree::robot::ChannelPublisher;
using unitree::robot::ChannelSubscriber;
using unitree_go::msg::dds_::WirelessController_;
using unitree_hg::msg::dds_::LowCmd_;
using unitree_hg::msg::dds_::LowState_;
using namespace navigation_bridge;
using namespace navigation_bridge::arm;

namespace
{
std::atomic<bool> running{true};
void stopHandler(int) {running.store(false, std::memory_order_release);}

struct Options
{
  std::string socket_path{"/tmp/g1_arm_outlet.sock"}, status_socket{"/tmp/g1_navigation_bridge.sock"};
  std::string model_path, end_effector{"rubber_hand"}, network_interface{"eth0"};
  std::string topic{"rt/arm_sdk"}, state_topic{"rt/lowstate"}, remote_topic{"rt/wirelesscontroller"};
  std::string marker_path;
  int domain_id{0};
  bool release_and_exit{false};
};
Options parseOptions(int argc, char **argv)
{
  Options out;
  for (int i = 1; i < argc; ++i) {
    const std::string key(argv[i]);
    if (i + 1 >= argc) throw std::invalid_argument("Missing value for " + key);
    const char *value = argv[++i];
    if (key == "--socket") out.socket_path = value;
    else if (key == "--status-socket") out.status_socket = value;
    else if (key == "--model") out.model_path = value;
    else if (key == "--end-effector") out.end_effector = value;
    else if (key == "--interface") out.network_interface = value;
    else if (key == "--topic") out.topic = value;
    else if (key == "--state-topic") out.state_topic = value;
    else if (key == "--remote-topic") out.remote_topic = value;
    else if (key == "--marker") out.marker_path = value;
    else if (key == "--domain") {
      char *end = nullptr; const long parsed = std::strtol(value, &end, 10);
      if (*end || end == value || parsed < 0 || parsed > 232) throw std::invalid_argument("Invalid domain");
      out.domain_id = static_cast<int>(parsed);
    } else if (key == "--release-and-exit") {
      if (std::string(value) != "true" && std::string(value) != "false")
        throw std::invalid_argument("--release-and-exit must be true or false");
      out.release_and_exit = std::string(value) == "true";
    } else throw std::invalid_argument("Unknown option " + key);
  }
  if (out.model_path.empty()) throw std::invalid_argument("--model is required");
  if (out.socket_path.empty() || out.socket_path.size() >= sizeof(sockaddr_un::sun_path))
    throw std::invalid_argument("Invalid socket path");
  if (out.marker_path.empty()) out.marker_path = "/tmp/g1_arm_outlet_" + std::to_string(::getuid()) + ".engaged";
  return out;
}
// One process at a time may publish arm commands.
class ArmLease
{
public:
  ArmLease()
  {
    const auto path = "/tmp/g1_arm_sdk_" + std::to_string(::getuid()) + ".lock";
    lock_ = ::open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (lock_ < 0 || ::flock(lock_, LOCK_EX | LOCK_NB) != 0) {
      if (lock_ >= 0) ::close(lock_);
      throw std::runtime_error("Another arm outlet already owns rt/arm_sdk");
    }
  }
  ~ArmLease() {if (lock_ >= 0) ::close(lock_);}
  ArmLease(const ArmLease &) = delete;
  ArmLease &operator=(const ArmLease &) = delete;
private:
  int lock_{-1};
};
// Exists exactly while a command of this process may be in effect on the robot.
// A process killed with the arms taken leaves it behind for its successor.
class Marker
{
public:
  explicit Marker(std::string path) : path_(std::move(path)) {}
  bool present() const {return ::access(path_.c_str(), F_OK) == 0;}
  void set(bool held)
  {
    if (held == set_) return;
    if (held) {
      const int fd = ::open(path_.c_str(), O_CREAT | O_WRONLY | O_CLOEXEC | O_NOFOLLOW, 0600);
      if (fd >= 0) ::close(fd);
    } else ::unlink(path_.c_str());
    set_ = held;
  }
  void adopt() {set_ = true;}
private:
  std::string path_;
  bool set_{false};
};
// Same CRC32 as the rest of the Unitree low-level interface (see dds_wrapper/common/crc.h).
std::uint32_t crc32(const LowCmd_ &command)
{
  std::uint32_t result = 0xffffffff;
  const auto *bytes = reinterpret_cast<const unsigned char *>(&command);
  for (std::size_t i = 0; i < sizeof(command) / 4 - 1; ++i) {
    std::uint32_t word; std::memcpy(&word, bytes + i * 4, 4);
    for (std::uint32_t bit = 0x80000000; bit; bit >>= 1) {
      const bool top = result & 0x80000000; result <<= 1; if (top) result ^= 0x04c11db7;
      if (word & bit) result ^= 0x04c11db7;
    }
  }
  return result;
}
}

int main(int argc, char **argv)
{
  bool initialized = false;
  try {
    const auto options = parseOptions(argc, argv);
    const Model model = Model::load(options.model_path, options.end_effector);
    ArmLease lease;
    // --release-and-exit is an operator action that works without the service socket.
    std::unique_ptr<UnixDatagramReceiver> receiver;
    if (!options.release_and_exit) receiver = std::make_unique<UnixDatagramReceiver>(options.socket_path);
    std::signal(SIGINT, stopHandler); std::signal(SIGTERM, stopHandler);
    ChannelFactory::Instance()->Init(options.domain_id, options.network_interface);
    initialized = true;

    ArmOutletCore core(model);
    std::mutex mutex;
    Feedback feedback;
    Conditions conditions;
    std::uint8_t mode_machine = 0;
    // Handheld activity as this process sees it, independent of the navigation outlet.
    ManualGate gate(1, true);

    auto publisher = std::make_unique<ChannelPublisher<LowCmd_>>(options.topic);
    publisher->InitChannel();
    auto state = std::make_unique<ChannelSubscriber<LowState_>>(options.state_topic);
    state->InitChannel([&](const void *data) {
      const auto &message = *static_cast<const LowState_ *>(data);
      const auto remote = decodeG1Remote(message.wireless_remote());
      const auto now = steadyNs();
      std::lock_guard<std::mutex> guard(mutex);
      for (int i = 0; i < kJoints; ++i) {
        feedback.q[i] = message.motor_state()[model.firstMotor() + i].q();
        feedback.dq[i] = message.motor_state()[model.firstMotor() + i].dq();
      }
      feedback.seen = true; feedback.stamp_ns = now; mode_machine = message.mode_machine();
      gate.remote(remote, RemoteSource::LowState, now);
    }, 1);
    auto remote = std::make_unique<ChannelSubscriber<WirelessController_>>(options.remote_topic);
    remote->InitChannel([&](const void *data) {
      const auto &message = *static_cast<const WirelessController_ *>(data);
      std::lock_guard<std::mutex> guard(mutex);
      gate.remote(message.lx(), message.ly(), message.rx(), message.ry(), message.keys(), steadyNs());
    }, 1);

    OutletStatusClient status_client(options.status_socket);
    Marker marker(options.marker_path);
    const auto period = std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / model.control().rate_hz));
    const bool leftover = marker.present();
    if (leftover) marker.adopt();
    // Arms a dead predecessor may still hold, or that the operator wants back now.
    Recovery recovery(leftover, options.release_and_exit, steadyNs());
    std::string reported;
    auto next = std::chrono::steady_clock::now();
    bool stopping = false;
    while (true) {
      const auto now = steadyNs();
      status_client.query(now);
      IpcStatus outlet_status;
      const bool have_status = status_client.receive(outlet_status);
      Output output;
      {
        std::lock_guard<std::mutex> guard(mutex);
        if (have_status) applyStatus(outlet_status, now, conditions);
        gate.tick(now);
        conditions.takeover = !gate.ready(now);
        const bool exiting = !running.load(std::memory_order_acquire);
        recovery.step(core, feedback, now, exiting);
        if (exiting && !stopping) {
          stopping = true; core.shutdown(wallNs());
        }
        output = core.tick(feedback, conditions, now, wallNs());
        marker.set(core.holdsArms() || recovery.pending() || recovery.keepMarker());
        const std::string line = std::string(core.stateName()) + (core.fault().empty() ? "" : " fault=" + core.fault()) +
          (recovery.waiting() ? " waiting for joint state to take the arms back" : "") +
          (recovery.failed() ? " could not take the arms back: no joint state" : "");
        if (line != reported) {std::fprintf(stderr, "g1_arm_sdk: %s\n", line.c_str()); reported = line;}
      }
      if (output.publish) {
        LowCmd_ command{};
        command.mode_pr() = 0; command.mode_machine() = mode_machine;
        for (int i = 0; i < kJoints; ++i) {
          auto &motor = command.motor_cmd()[model.firstMotor() + i];
          motor.mode() = static_cast<std::uint8_t>(model.control().motor_mode);
          motor.q() = static_cast<float>(output.q[i]); motor.dq() = 0.0F; motor.tau() = 0.0F;
          motor.kp() = static_cast<float>(model.control().kp[i]); motor.kd() = static_cast<float>(model.control().kd[i]);
        }
        command.motor_cmd()[model.weightMotor()].q() = static_cast<float>(output.weight);
        command.crc() = crc32(command);
        if (!publisher->Write(command)) std::fprintf(stderr, "g1_arm_sdk: arm command not published\n");
      }
      if ((stopping || options.release_and_exit) && !recovery.pending() && !output.publish) break;
      next += period;
      const auto wait = std::chrono::duration_cast<std::chrono::milliseconds>(next - std::chrono::steady_clock::now());
      if (wait.count() < -200) next = std::chrono::steady_clock::now();  // never burst after a stall
      if (receiver) serveRequests(receiver->fd(), static_cast<int>(std::max<long>(0, wait.count())), core, mutex,
                                  feedback, conditions);
      std::this_thread::sleep_until(next);
    }
    // A hand-back that never happened keeps the predecessor's marker for the next start.
    if (!recovery.keepMarker()) marker.set(false);
    // Subscribers own callbacks capturing local state: destroy them first.
    remote.reset(); state.reset(); publisher.reset();
    ChannelFactory::Instance()->Release();
    return options.release_and_exit && recovery.failed() ? 1 : 0;
  } catch (const std::exception &error) {
    std::fprintf(stderr, "g1_arm_sdk: %s\n", error.what());
    if (initialized) ChannelFactory::Instance()->Release();
    return 1;
  }
}
