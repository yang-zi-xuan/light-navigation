#include "navigation_bridge/arm_mode_coordinator.hpp"
#include "navigation_bridge/arm_step.hpp"
#include "navigation_bridge/arm_sdk_startup.hpp"
#include "navigation_bridge/loco_sink.hpp"
#include "navigation_bridge/outlet_core.hpp"
#include "navigation_bridge/pelvis_motion.hpp"
#include "navigation_bridge/unitree_crc.hpp"
#include "navigation_bridge/unix_datagram_receiver.hpp"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <mutex>
#include <poll.h>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <unitree/idl/go2/WirelessController_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/ros2/Odometry_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>

using unitree::robot::ChannelFactory;
using unitree::robot::ChannelPublisher;
using unitree::robot::ChannelSubscriber;
using unitree_go::msg::dds_::WirelessController_;
using unitree_hg::msg::dds_::LowState_;
using nav_msgs::msg::dds_::Odometry_;
using namespace navigation_bridge;

namespace
{
std::atomic<bool> running{true};
void stopHandler(int) {running.store(false, std::memory_order_release);}
std::int64_t steadyNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
std::uint64_t nonce()
{
  std::random_device random;
  return ((static_cast<std::uint64_t>(random()) << 32U) ^ random()) & 0x7fffffffffffffffULL;
}
struct Options
{
  std::string socket_path{"/tmp/g1_navigation_bridge.sock"}, network_interface{"eth0"};
  std::string dds_topic{"rt/vln/stick"}, remote_topic{"rt/wirelesscontroller"};
  // Output backend chosen by the operator's start entry; reported in every status.
  std::string sink{"stick"};
  int domain_id{0};
  double timeout_s{0.2};
  bool fusion{false};
  // Official controller output (--sink loco).
  LocoConfig loco;
  double rpc_timeout_s{0.3};
  bool auto_arm_mode{false};
  // Read-only: print the official controller's mode and state machine, send nothing else.
  bool probe_only{false};
  int probe_count{0};
};
double number(const std::string &key, const char *value)
{
  char *end = nullptr; const double parsed = std::strtod(value, &end);
  if (*end || end == value || !std::isfinite(parsed)) throw std::invalid_argument("Invalid number for " + key);
  return parsed;
}
std::vector<int> integers(const std::string &key, const char *value)
{
  std::vector<int> out; const std::string text(value); std::size_t start = 0;
  while (start <= text.size()) {
    const auto comma = text.find(',', start);
    const auto item = text.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
    if (!item.empty()) {
      char *end = nullptr; const long parsed = std::strtol(item.c_str(), &end, 10);
      if (*end || parsed < -32768 || parsed > 32767) throw std::invalid_argument("Invalid integer list for " + key);
      out.push_back(static_cast<int>(parsed));
    }
    if (comma == std::string::npos) break;
    start = comma + 1;
  }
  return out;
}
bool boolean(const std::string &key, const char *value)
{
  const std::string text(value);
  if (text != "true" && text != "false") throw std::invalid_argument(key + " must be true or false");
  return text == "true";
}
Options parseOptions(int argc, char **argv)
{
  Options out;
  for (int i = 1; i < argc; ++i) {
    const std::string key(argv[i]);
    if (i + 1 >= argc) throw std::invalid_argument("Missing value for " + key);
    const char *value = argv[++i];
    if (key == "--socket") out.socket_path = value;
    else if (key == "--interface") out.network_interface = value;
    else if (key == "--topic") out.dds_topic = value;
    else if (key == "--remote-topic") out.remote_topic = value;
    else if (key == "--domain") {
      char *end = nullptr; const long parsed = std::strtol(value, &end, 10);
      if (*end || end == value || parsed < 0 || parsed > 232) throw std::invalid_argument("Invalid domain");
      out.domain_id = static_cast<int>(parsed);
    } else if (key == "--timeout") {
      char *end = nullptr; out.timeout_s = std::strtod(value, &end);
      if (*end || end == value || !std::isfinite(out.timeout_s) || out.timeout_s <= 0)
        throw std::invalid_argument("Invalid timeout");
    } else if (key == "--sink") {
      if (std::string(value) != "stick" && std::string(value) != "loco")
        throw std::invalid_argument("--sink must be stick or loco");
      out.sink = value;
    } else if (key == "--fusion") out.fusion = boolean(key, value);
    else if (key == "--probe-only") out.probe_only = boolean(key, value);
    else if (key == "--probe-count") out.probe_count = static_cast<int>(number(key, value));
    else if (key == "--rpc-timeout") out.rpc_timeout_s = number(key, value);
    else if (key == "--loco-deadband") out.loco.deadband = number(key, value);
    else if (key == "--loco-forward") out.loco.forward_speed_mps = number(key, value);
    else if (key == "--loco-backward") out.loco.backward_speed_mps = number(key, value);
    else if (key == "--loco-lateral") out.loco.lateral_speed_mps = number(key, value);
    else if (key == "--loco-yaw") out.loco.yaw_speed_rad_s = number(key, value);
    else if (key == "--loco-send-rate") out.loco.send_period_s = 1.0 / number(key, value);
    else if (key == "--loco-duration") out.loco.command_duration_s = number(key, value);
    else if (key == "--loco-neutral-duration") out.loco.neutral_duration_s = number(key, value);
    else if (key == "--loco-poll-period") out.loco.poll_period_s = number(key, value);
    else if (key == "--loco-walking-fsm") out.loco.walking_fsm_ids = integers(key, value);
    else if (key == "--loco-walking-modes") out.loco.walking_fsm_modes = integers(key, value);
    else if (key == "--loco-arm-only-fsm") out.loco.arm_only_fsm_ids = integers(key, value);
    else if (key == "--loco-arm-only-modes") out.loco.arm_only_fsm_modes = integers(key, value);
    else if (key == "--loco-auto-arm-mode") out.auto_arm_mode = boolean(key, value);
    else throw std::invalid_argument("Unknown option " + key);
  }
  if ((out.sink == "loco" || out.probe_only) &&
      (!validLocoConfig(out.loco) || !std::isfinite(out.rpc_timeout_s) || out.rpc_timeout_s <= 0))
    throw std::invalid_argument("Invalid official controller output options");
  if (out.socket_path.empty() || out.socket_path.size() >= sizeof(sockaddr_un::sun_path))
    throw std::invalid_argument("Invalid socket path");
  return out;
}
class ActuatorLease
{
public:
  ActuatorLease()
  {
    // Keep Longan's global output lease even for bridges using different sockets.
    const auto lock_path = "/tmp/g1_navigation_sdk_" + std::to_string(::getuid()) + ".lock";
    lock_ = ::open(lock_path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (lock_ < 0 || ::flock(lock_, LOCK_EX | LOCK_NB) != 0) {
      if (lock_ >= 0) ::close(lock_);
      throw std::runtime_error("Another navigation SDK output bridge already owns the actuator outlet");
    }
  }
  ~ActuatorLease() {if (lock_ >= 0) ::close(lock_);}
  ActuatorLease(const ActuatorLease &) = delete;
  ActuatorLease &operator=(const ActuatorLease &) = delete;
private:
  int lock_{-1};
};
// The custom policy controller reads these axes as a second handheld.
class StickSink final : public OutletSink
{
public:
  explicit StickSink(ChannelPublisher<WirelessController_> &publisher) : publisher_(publisher) {}
  bool write(const OutletAxes &axes) override
  {
    WirelessController_ output;
    output.lx() = axes.lx; output.ly() = axes.ly; output.rx() = axes.rx; output.ry() = axes.ry;
    output.keys() = axes.keys;
    return publisher_.Write(output);
  }
  bool neutral() override {return write(OutletAxes{});}
private:
  ChannelPublisher<WirelessController_> &publisher_;
};
// The official controller's own services. Used from one thread only.
class SdkLocoApi final : public LocoApi
{
public:
  explicit SdkLocoApi(double timeout_s)
  {
    loco_.SetTimeout(static_cast<float>(timeout_s)); loco_.Init();
    switcher_.SetTimeout(static_cast<float>(timeout_s)); switcher_.Init();
  }
  int setVelocity(float vx, float vy, float omega, float duration_s) override
  {
    return loco_.SetVelocity(vx, vy, omega, duration_s);
  }
  int fsm(int &fsm_id, int &fsm_mode) override
  {
    const int result = loco_.GetFsmId(fsm_id);
    return result ? result : loco_.GetFsmMode(fsm_mode);
  }
  int mode(std::string &name) override
  {
    std::string form;
    return switcher_.CheckMode(form, name);
  }
  int setFsmId(int id) override {return loco_.SetFsmId(id);}
private:
  unitree::robot::g1::LocoClient loco_;
  unitree::robot::b2::MotionSwitcherClient switcher_;
};
// Read-only look at the official controller: two status queries per line, no
// velocity, no mode change, no output lease and no IPC socket.
int probe(const Options &options)
{
  ChannelFactory::Instance()->Init(options.domain_id, options.network_interface);
  {
    SdkLocoApi api(options.rpc_timeout_s);
    for (int index = 0; running.load() && (options.probe_count <= 0 || index < options.probe_count); ++index) {
      std::string name; int fsm_id = 0, fsm_mode = 0;
      const auto started = steadyNs();
      const int mode_code = api.mode(name);
      const int fsm_code = api.fsm(fsm_id, fsm_mode);
      std::printf("{\"mode_code\":%d,\"mode\":\"%s\",\"fsm_code\":%d,\"fsm_id\":%d,\"fsm_mode\":%d,\"rpc_ms\":%.1f}\n",
        mode_code, name.c_str(), fsm_code, fsm_id, fsm_mode, (steadyNs() - started) * 1e-6);
      std::fflush(stdout);
      std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(options.loco.poll_period_s * 1000)));
    }
  }
  ChannelFactory::Instance()->Release();
  return 0;
}
class Receiver
{
public:
  explicit Receiver(const std::string &path) : socket_(path) {}
  int fd() const {return socket_.fd();}
private:
  // Declaration order is significant: claim the output before binding, release
  // the socket before releasing the output. Existing sockets are never unlinked.
  ActuatorLease lease_;
  UnixDatagramReceiver socket_;
};

std::optional<bool> bodyStationary(const LowState_ &message, bool &imu_stable)
{
  const auto &rpy = message.imu_state().rpy();
  const auto &gyro = message.imu_state().gyroscope();
  imu_stable = false;
  if (!std::isfinite(rpy[0]) || !std::isfinite(rpy[1]) ||
      !std::isfinite(gyro[0]) || !std::isfinite(gyro[1]) || !std::isfinite(gyro[2]))
    return std::nullopt;
  imu_stable = std::abs(rpy[0]) <= 0.3 && std::abs(rpy[1]) <= 0.3 &&
    std::hypot(gyro[0], gyro[1], gyro[2]) <= 0.35;
  bool still = imu_stable;
  for (std::size_t i = 0; i < 12; ++i) {
    const auto &motor = message.motor_state()[i];
    if (!std::isfinite(motor.q()) || !std::isfinite(motor.dq())) return std::nullopt;
    if (std::abs(motor.dq()) > 0.15) still = false;
  }
  return still;
}

bool armMarkerAbsent(const std::string &arm_marker)
{
  struct stat info{};
  return ::lstat(arm_marker.c_str(), &info) != 0 && errno == ENOENT;
}

bool remoteNeutral(const IpcStatus &status)
{
  return (status.flags & (Fusion | RemoteFresh)) == (Fusion | RemoteFresh) &&
         !(status.flags & (ManualLatched | RemoteActive));
}

bool safeForArmMode(const IpcStatus &status)
{
  return remoteNeutral(status) && !(status.flags & Paused);
}
}

int main(int argc, char **argv)
{
  bool initialized = false;
  try {
    const auto options = parseOptions(argc, argv);
    std::signal(SIGINT, stopHandler); std::signal(SIGTERM, stopHandler);
    if (options.probe_only) return probe(options);
    Receiver receiver(options.socket_path);
    ChannelFactory::Instance()->Init(options.domain_id, options.network_interface);
    initialized = true;
    const bool loco = options.sink == "loco";
    // Only the selected output exists: the official mode never publishes the joystick topic.
    std::unique_ptr<ChannelPublisher<WirelessController_>> publisher;
    std::unique_ptr<StickSink> stick_sink;
    std::unique_ptr<LocoSink> loco_sink;
    if (loco) {
      loco_sink = std::make_unique<LocoSink>(options.loco);
    } else {
      publisher = std::make_unique<ChannelPublisher<WirelessController_>>(options.dds_topic);
      publisher->InitChannel();
      stick_sink = std::make_unique<StickSink>(*publisher);
    }
    OutletSink &sink = loco ? static_cast<OutletSink &>(*loco_sink) : static_cast<OutletSink &>(*stick_sink);
    OutletCore core(nonce(), options.fusion, sink, options.timeout_s,
      loco ? SinkKind::Loco : SinkKind::Stick, loco);
    const auto arm_marker = "/tmp/g1_arm_outlet_" + std::to_string(::getuid()) + ".engaged";
    const auto command_expiry = static_cast<std::int64_t>(
      (std::max(options.loco.command_duration_s, ArmStep::kMaxCommandSeconds) + options.rpc_timeout_s) * 1e9);
    ArmModeCoordinator arm_mode(options.auto_arm_mode, command_expiry);
    ArmStep arm_step;
    arm::NativeBodyClock body_clock;
    PelvisMotion pelvis_motion;
    if (loco && !armMarkerAbsent(arm_marker)) {
      arm_mode.requireRecovery();
      core.inhibitArmVelocity(true);
    }
    std::mutex output_mutex;
    // All callers hold output_mutex. The native arm outlet's fresh heartbeat
    // distinguishes active control from takeover, release or a leftover marker.
    auto permits_step = [&](std::uint64_t owner, std::int64_t now) {
      return loco && arm_mode.permitsStep(owner, now, safeForArmMode(core.status(now)));
    };
    auto watch_step = [&](std::int64_t now) {
      if (arm_step.active()) arm_step.watch(now, permits_step(arm_step.owner(), now));
    };
    std::unique_ptr<ChannelSubscriber<WirelessController_>> remote;
    std::unique_ptr<ChannelSubscriber<LowState_>> low_remote;
    std::unique_ptr<ChannelSubscriber<Odometry_>> pelvis_odom;
    if (options.fusion) {
      if (loco) {
        pelvis_odom = std::make_unique<ChannelSubscriber<Odometry_>>("rt/state_estimator/odom_pelvis");
        pelvis_odom->InitChannel([&](const void *data) {
          const auto &odom = *static_cast<const Odometry_ *>(data);
          const auto &stamp = odom.header().stamp();
          std::lock_guard<std::mutex> guard(output_mutex);
          const auto now = steadyNs();
          if (odom.header().frame_id() != "odom" || odom.child_frame_id() != "pelvis" ||
              stamp.sec() <= 0 || stamp.nanosec() >= 1000000000U) {
            pelvis_motion.reset();
            arm_mode.pelvisSample(false, now);
            return;
          }
          const auto &p = odom.pose().pose().position();
          const auto &v = odom.twist().twist().linear();
          const auto source = static_cast<std::int64_t>(stamp.sec()) * 1000000000 + stamp.nanosec();
          const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
          arm_mode.pelvisSample(pelvis_motion.observe(source, wall, now,
            {p.x(), p.y(), p.z()}, {v.x(), v.y(), v.z()}), now);
        }, 1);
      }
      remote = std::make_unique<ChannelSubscriber<WirelessController_>>(options.remote_topic);
      remote->InitChannel([&](const void *data) {
        const auto &message = *static_cast<const WirelessController_ *>(data);
        std::lock_guard<std::mutex> guard(output_mutex);
        const auto now = steadyNs();
        core.remote({message.lx(), message.ly(), message.rx(), message.ry(), message.keys()},
          RemoteSource::WirelessController, now);
        if (arm_mode.inhibited()) arm_mode.watch(now, safeForArmMode(core.status(now)));
        watch_step(now);
        if (core.neutralFailed()) running.store(false);
      }, 1);
      low_remote = std::make_unique<ChannelSubscriber<LowState_>>("rt/lowstate");
      low_remote->InitChannel([&](const void *data) {
        const auto &message = *static_cast<const LowState_ *>(data);
        const auto input = decodeG1Remote(message.wireless_remote());
        if (loco && unitreeCrc32(message) != message.crc()) return;
        std::lock_guard<std::mutex> guard(output_mutex);
        const auto now = steadyNs();
        if (loco) {
          if (!body_clock.accept(message.tick(), now)) return;
          bool imu_stable = false;
          const auto stationary = bodyStationary(message, imu_stable);
          arm_mode.bodySample(stationary, now, imu_stable);
        }
        core.remote(input, RemoteSource::LowState, now);
        if (arm_mode.inhibited()) arm_mode.watch(now, safeForArmMode(core.status(now)));
        watch_step(now);
        if (core.neutralFailed()) running.store(false);
      }, 1);
    }
    std::thread worker;
    if (loco) {
      worker = std::thread([&]() {
        // Every blocking call to the official controller happens on this thread.
        SdkLocoApi api(options.rpc_timeout_s);
        LocoDriver driver(options.loco);
        std::string reported;
        while (running.load(std::memory_order_acquire)) {
          const auto seen = driver.step(steadyNs(), api, *loco_sink);
          int requested = 0;
          std::optional<ArmStep::Command> step_command;
          {
            std::lock_guard<std::mutex> guard(output_mutex);
            const auto now = steadyNs();
            if (seen) {
              core.observe(seen->walking, seen->fsm_id, seen->fsm_mode, seen->state);
              arm_mode.observe(*seen, now);
            }
            if (arm_mode.inhibited()) {
              requested = arm_mode.advance(now, safeForArmMode(core.status(now)),
                                           armMarkerAbsent(arm_marker), arm_step.active());
              core.inhibitArmVelocity(arm_mode.inhibited());
            }
            watch_step(now);
            if (!running.load(std::memory_order_acquire)) arm_step.interrupt();
            step_command = arm_step.next(now);
          }
          if (step_command) {
            const auto &v = step_command->velocity;
            int code = -1;
            try {
              code = api.setVelocity(v.vx, v.vy, v.omega, step_command->duration_s);
            } catch (const std::exception &error) {
              std::fprintf(stderr, "navigation_bridge_sdk: arm step RPC failed: %s\n", error.what());
            }
            std::lock_guard<std::mutex> guard(output_mutex);
            const auto now = steadyNs();
            watch_step(now);
            arm_step.complete(*step_command, code, now);
            arm_mode.stepRpcComplete(now, step_command->stop, code == 0);
          }
          if (requested) {
            std::lock_guard<std::mutex> guard(output_mutex);
            const auto now = steadyNs();
            if (arm_step.active() ||
                !arm_mode.permitWrite(now, safeForArmMode(core.status(now)), armMarkerAbsent(arm_marker)))
              requested = 0;
          }
          if (requested && running.load(std::memory_order_acquire)) {
            int result = -1;
            try {
              result = api.setFsmId(requested);
            } catch (const std::exception &error) {
              std::fprintf(stderr, "navigation_bridge_sdk: official FSM RPC failed: %s\n", error.what());
            }
            std::lock_guard<std::mutex> guard(output_mutex);
            arm_mode.complete(result, steadyNs());
            if (result) {
              std::fprintf(stderr, "navigation_bridge_sdk: official FSM %d request returned %d\n", requested, result);
            }
          }
          if (seen) {
            const std::string line = std::string(controllerStateName(static_cast<std::uint8_t>(seen->state))) +
              " mode=" + seen->mode_name + " fsm_id=" + std::to_string(seen->fsm_id) +
              " fsm_mode=" + std::to_string(seen->fsm_mode);
            if (line != reported) {
              std::fprintf(stderr, "navigation_bridge_sdk: official controller %s\n", line.c_str());
              reported = line;
            }
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        bool stop_step = false;
        {
          std::lock_guard<std::mutex> guard(output_mutex);
          stop_step = arm_step.active();
        }
        if (stop_step) api.setVelocity(0, 0, 0, static_cast<float>(options.loco.neutral_duration_s));
        driver.finish(api, *loco_sink);
      });
    }
    // Declared after everything the worker touches: an exception below stops and
    // joins it before the core, the sink and the lock are destroyed.
    struct WorkerJoin
    {
      std::thread &thread;
      ~WorkerJoin() {running.store(false, std::memory_order_release); if (thread.joinable()) thread.join();}
    } worker_join{worker};
    while (running.load(std::memory_order_acquire)) {
      pollfd descriptor{receiver.fd(), POLLIN, 0};
      const int ready = ::poll(&descriptor, 1, 20);
      if (ready < 0 && errno != EINTR) throw std::runtime_error("SDK bridge poll failed");
      if (ready > 0 && (descriptor.revents & POLLIN)) {
        // Bounded drains keep the handheld callback from waiting behind an IPC flood.
        for (int drained = 0; drained < 32; ++drained) {
          IpcCommand packet;
          sockaddr_un peer{}; socklen_t peer_size = sizeof(peer);
          const auto bytes = ::recvfrom(receiver.fd(), &packet, sizeof(packet), MSG_DONTWAIT | MSG_TRUNC,
            reinterpret_cast<sockaddr *>(&peer), &peer_size);
          if (bytes < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
          if (bytes != static_cast<ssize_t>(sizeof(packet)) || !validIpcCommand(packet)) continue;
          std::lock_guard<std::mutex> guard(output_mutex);
          const auto now = steadyNs();
          arm_mode.armActivity(packet, now);
          const auto priority = core.status(now);
          arm_mode.watch(now, safeForArmMode(priority));
          watch_step(now);
          IpcStatus status;
          bool reply = true;
          if (isArmStepCommand(packet.kind)) {
            const auto owner = armModeOwner(packet);
            const bool permitted = packet.kind == IpcKind::ArmStepCancel ?
              arm_mode.owns(owner) : permits_step(owner, now);
            const auto outcome = arm_step.request(packet, now, permitted);
            status = core.status(now, packet.sequence, outcome != 0);
            status.flags |= outcome;
          } else if (isArmModeCommand(packet.kind)) {
            const bool accepted = loco && arm_mode.command(packet.kind, armModeOwner(packet), now,
              safeForArmMode(priority), armMarkerAbsent(arm_marker));
            if (accepted && packet.kind == IpcKind::ArmAbort && !arm_mode.inhibited()) core.holdForResume();
            core.inhibitArmVelocity(arm_mode.inhibited());
            status = core.status(now, packet.sequence, accepted);
          } else {
            if (packet.kind == IpcKind::Resume && loco && arm_mode.inhibited() &&
                arm_mode.resume(now, remoteNeutral(priority), armMarkerAbsent(arm_marker), arm_step.active())) {
              core.inhibitArmVelocity(false);
            }
            reply = core.packet(packet, now, status);
          }
          if (reply) {
            arm_mode.watch(now, safeForArmMode(status));
            watch_step(now);
            status.reserved2 = arm_mode.state();
            if (arm_mode.ready()) status.flags |= ArmRegularReserved;
            ::sendto(receiver.fd(), &status, sizeof(status), MSG_DONTWAIT,
              reinterpret_cast<sockaddr *>(&peer), peer_size);
          }
        }
        std::lock_guard<std::mutex> guard(output_mutex);
        if (!core.flush(steadyNs())) throw std::runtime_error("SDK output publication failed");
      }
      {
        std::lock_guard<std::mutex> guard(output_mutex);
        const auto now = steadyNs();
        core.tick(now);
        watch_step(now);
        if (core.neutralFailed()) running.store(false);
      }
    }
    {
      std::lock_guard<std::mutex> guard(output_mutex); core.stop();
    }
    // The worker sends its final zero velocity before the subscribers go away.
    running.store(false, std::memory_order_release);
    if (worker.joinable()) worker.join();
    // Subscribers own callbacks capturing the core and publisher: destroy them first.
    pelvis_odom.reset();
    low_remote.reset();
    remote.reset();
    publisher.reset();
    ChannelFactory::Instance()->Release();
    return 0;
  } catch (const std::exception &error) {
    std::fprintf(stderr, "navigation_bridge_sdk: %s\n", error.what());
    if (initialized) ChannelFactory::Instance()->Release();
    return 1;
  }
}
