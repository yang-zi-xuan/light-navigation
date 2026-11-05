#include "navigation_bridge/manual_gate.hpp"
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
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <unitree/idl/go2/WirelessController_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

using unitree::robot::ChannelFactory;
using unitree::robot::ChannelPublisher;
using unitree::robot::ChannelSubscriber;
using unitree_go::msg::dds_::WirelessController_;
using unitree_hg::msg::dds_::LowState_;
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
  int domain_id{0};
  double timeout_s{0.2};
  bool fusion{false};
};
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
    } else if (key == "--fusion") {
      if (std::string(value) != "true" && std::string(value) != "false")
        throw std::invalid_argument("--fusion must be true or false");
      out.fusion = std::string(value) == "true";
    } else throw std::invalid_argument("Unknown option " + key);
  }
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
}

int main(int argc, char **argv)
{
  bool initialized = false;
  try {
    const auto options = parseOptions(argc, argv);
    Receiver receiver(options.socket_path);
    std::signal(SIGINT, stopHandler); std::signal(SIGTERM, stopHandler);
    ChannelFactory::Instance()->Init(options.domain_id, options.network_interface);
    initialized = true;
    auto publisher = std::make_unique<ChannelPublisher<WirelessController_>>(options.dds_topic);
    publisher->InitChannel();
    ManualGate gate(nonce(), options.fusion);
    std::mutex output_mutex;
    WirelessController_ zero;
    zero.lx() = zero.ly() = zero.rx() = zero.ry() = 0; zero.keys() = 0;
    bool zero_sent = true;
    std::int64_t last_output_ns = 0;
    std::uint64_t last_sequence = 0;
    auto send_zero = [&]() {
      if (!zero_sent) {
        if (!publisher->Write(zero)) running.store(false);
        zero_sent = true;
      }
    };
    std::unique_ptr<ChannelSubscriber<WirelessController_>> remote;
    std::unique_ptr<ChannelSubscriber<LowState_>> low_remote;
    if (options.fusion) {
      remote = std::make_unique<ChannelSubscriber<WirelessController_>>(options.remote_topic);
      remote->InitChannel([&](const void *data) {
        const auto &message = *static_cast<const WirelessController_ *>(data);
        std::lock_guard<std::mutex> guard(output_mutex);
        gate.remote(message.lx(), message.ly(), message.rx(), message.ry(), message.keys(), steadyNs());
        if (!gate.ready(steadyNs())) send_zero();
      }, 1);
      low_remote = std::make_unique<ChannelSubscriber<LowState_>>("rt/lowstate");
      low_remote->InitChannel([&](const void *data) {
        const auto input = decodeG1Remote(static_cast<const LowState_ *>(data)->wireless_remote());
        std::lock_guard<std::mutex> guard(output_mutex);
        gate.remote(input, RemoteSource::LowState, steadyNs());
        if (!gate.ready(steadyNs())) send_zero();
      }, 1);
    }
    while (running.load(std::memory_order_acquire)) {
      pollfd descriptor{receiver.fd(), POLLIN, 0};
      const int ready = ::poll(&descriptor, 1, 20);
      if (ready < 0 && errno != EINTR) throw std::runtime_error("SDK bridge poll failed");
      if (ready > 0 && (descriptor.revents & POLLIN)) {
        // Bounded drains keep the handheld callback from waiting behind an IPC flood.
        IpcCommand newest;
        bool have_command = false;
        for (int drained = 0; drained < 32; ++drained) {
          IpcCommand packet;
          sockaddr_un peer{}; socklen_t peer_size = sizeof(peer);
          const auto bytes = ::recvfrom(receiver.fd(), &packet, sizeof(packet), MSG_DONTWAIT | MSG_TRUNC,
            reinterpret_cast<sockaddr *>(&peer), &peer_size);
          if (bytes < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
          if (bytes != static_cast<ssize_t>(sizeof(packet)) || !validIpcCommand(packet)) continue;
          std::lock_guard<std::mutex> guard(output_mutex);
          const auto now = steadyNs();
          bool accepted = false;
          if (packet.kind == IpcKind::Resume) accepted = gate.resume(now);
          else if (packet.kind == IpcKind::Pause) {
            gate.setEnabled(false); have_command = false; send_zero(); accepted = true;
          } else if (packet.kind == IpcKind::Enable) {
            gate.setEnabled(true); accepted = true;
          } else if (packet.kind == IpcKind::Clear) {
            have_command = false; send_zero(); accepted = true;
          } else if (packet.kind == IpcKind::Command && packet.sequence > last_sequence && gate.accept(packet, now)) {
            last_sequence = packet.sequence;
            newest = packet; have_command = true; accepted = true;
          }
          if (packet.kind != IpcKind::Command) {
            const auto status = gate.status(now, packet.sequence, accepted);
            ::sendto(receiver.fd(), &status, sizeof(status), MSG_DONTWAIT,
              reinterpret_cast<sockaddr *>(&peer), peer_size);
          }
        }
        if (have_command) {
          std::lock_guard<std::mutex> guard(output_mutex);
          // The handheld or an explicit pause can change priority while draining.
          const auto now = steadyNs(); gate.tick(now);
          if (gate.ready(now)) {
            WirelessController_ output;
            output.lx() = newest.lx; output.ly() = newest.ly;
            output.rx() = newest.rx; output.ry() = newest.ry; output.keys() = newest.keys;
            if (!publisher->Write(output)) throw std::runtime_error("SDK output publication failed");
            last_output_ns = steadyNs(); zero_sent = false;
          }
        }
      }
      {
        std::lock_guard<std::mutex> guard(output_mutex);
        const auto now = steadyNs(); gate.tick(now);
        if (!gate.ready(now) || (last_output_ns && now - last_output_ns > options.timeout_s * 1e9)) send_zero();
      }
    }
    {
      std::lock_guard<std::mutex> guard(output_mutex); send_zero();
    }
    // Subscriber owns a callback capturing the gate and publisher: destroy it first.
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
