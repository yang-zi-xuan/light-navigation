// Arm outlet: takes the G1's arms and waist from the official controller through
// rt/arm_sdk, executes joint trajectories it has checked itself, and hands the
// arms back. Pure Unitree SDK2, no ROS. All decisions are in arm_outlet_core.hpp.
#include "navigation_bridge/arm_service.hpp"
#include "navigation_bridge/arm_sdk_startup.hpp"
#include "navigation_bridge/arm_gravity.hpp"
#include "navigation_bridge/manual_gate.hpp"
#include "navigation_bridge/official_arm_ik_client.hpp"
#include "navigation_bridge/unitree_crc.hpp"

#include <algorithm>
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
#include <optional>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

#include <unitree/idl/go2/WirelessController_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>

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
  std::string gravity_urdf, ik_socket{"/tmp/g1_arm_ik.sock"};
  std::string topic{"rt/arm_sdk"}, state_topic{"rt/lowstate"}, remote_topic{"rt/wirelesscontroller"};
  std::string marker_path;
  int domain_id{0};
  int probe_count{12};
  bool release_and_exit{false}, probe_only{false};
  ArmAdmissionMode admission_mode{ArmAdmissionMode::Qualified};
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
    else if (key == "--gravity-urdf") out.gravity_urdf = value;
    else if (key == "--ik-socket") out.ik_socket = value;
    else if (key == "--end-effector") out.end_effector = value;
    else if (key == "--interface") out.network_interface = value;
    else if (key == "--topic") out.topic = value;
    else if (key == "--state-topic") out.state_topic = value;
    else if (key == "--remote-topic") out.remote_topic = value;
    else if (key == "--marker") out.marker_path = value;
    else if (key == "--admission-mode") {
      const std::string mode(value);
      if (mode == "qualified") out.admission_mode = ArmAdmissionMode::Qualified;
      else if (mode == "integration") out.admission_mode = ArmAdmissionMode::Integration;
      else throw std::invalid_argument("--admission-mode must be qualified or integration");
    } else if (key == "--probe-count") {
      char *end = nullptr; const long parsed = std::strtol(value, &end, 10);
      if (*end || end == value || parsed < 10 || parsed > 100)
        throw std::invalid_argument("--probe-count must be an integer from 10 to 100");
      out.probe_count = static_cast<int>(parsed);
    } else if (key == "--probe-only") {
      if (std::string(value) != "true" && std::string(value) != "false")
        throw std::invalid_argument("--probe-only must be true or false");
      out.probe_only = std::string(value) == "true";
    }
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
  if (out.probe_only && out.release_and_exit)
    throw std::invalid_argument("--probe-only and --release-and-exit are mutually exclusive");
  if (out.topic != "rt/arm_sdk") throw std::invalid_argument("The arm outlet may publish only rt/arm_sdk");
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
  ArmMarkerKind kind() const
  {
    const int fd = ::open(path_.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) return errno == ENOENT ? ArmMarkerKind::Missing : ArmMarkerKind::Unknown;
    struct stat info{};
    char contents[64]{};
    const bool regular = ::fstat(fd, &info) == 0 && S_ISREG(info.st_mode);
    const auto count = regular ? ::read(fd, contents, sizeof(contents)) : -1;
    ::close(fd);
    if (count == 0) return ArmMarkerKind::Legacy;
    if (count == static_cast<ssize_t>(std::strlen(kNativePdMarker)) &&
        std::memcmp(contents, kNativePdMarker, count) == 0) return ArmMarkerKind::NativePd;
    return ArmMarkerKind::Unknown;
  }
  void set(bool held, bool native_pd = false)
  {
    if (held == set_) return;
    if (held) {
      const int fd = ::open(path_.c_str(), O_CREAT | O_EXCL | O_WRONLY | O_CLOEXEC | O_NOFOLLOW, 0600);
      if (fd < 0) throw std::runtime_error("Cannot create arm marker; operator handback required");
      const auto size = native_pd ? std::strlen(kNativePdMarker) : 0;
      const bool written = size == 0 || ::write(fd, kNativePdMarker, size) == static_cast<ssize_t>(size);
      const bool durable = written && ::fsync(fd) == 0;
      ::close(fd);
      // Preserve even a partial marker: an unknown marker also fails closed.
      if (!durable) throw std::runtime_error("Cannot persist arm marker; operator handback required");
    } else if (::unlink(path_.c_str()) != 0 && errno != ENOENT)
      throw std::runtime_error("Cannot remove arm marker after handback");
    set_ = held;
  }
  void adopt() {set_ = true;}
private:
  std::string path_;
  bool set_{false};
};
// The service, direct handback, and SDK probe all use this serialization path.
LowCmd_ armCommand(const Model &model, const Output &output, std::uint8_t mode_pr, std::uint8_t mode_machine)
{
  LowCmd_ command{};
  command.mode_pr() = mode_pr;command.mode_machine() = mode_machine;
  for (int i = 0; i < kJoints; ++i) {
    auto &motor = command.motor_cmd()[model.firstMotor() + i];
    motor.mode() = static_cast<std::uint8_t>(model.control().motor_mode);
    motor.q() = static_cast<float>(output.q[i]);motor.dq() = 0.0F;
    motor.tau() = static_cast<float>(output.tau[i]);
    motor.kp() = static_cast<float>(output.kp[i]);
    motor.kd() = static_cast<float>(output.kd[i]);
  }
  command.motor_cmd()[model.weightMotor()].q() = static_cast<float>(output.weight);
  command.crc() = unitreeCrc32(command);
  return command;
}

struct OfficialProbeState {
  std::string mode, form, error;
  int mode_code{-1}, fsm_code{-1}, fsm_mode_code{-1}, fsm{0}, fsm_mode{0};
  bool valid() const {
    return validArmProbeOfficialState(mode, fsm, fsm_mode, mode_code, fsm_code, fsm_mode_code);
  }
  Json::Value json() const {
    Json::Value out;
    out["mode"] = mode;out["form"] = form;out["fsm_id"] = fsm;out["fsm_mode"] = fsm_mode;
    out["rpc_return_codes"] = Json::Value(Json::arrayValue);
    for (int code : {mode_code, fsm_code, fsm_mode_code}) out["rpc_return_codes"].append(code);
    if (!error.empty()) out["error"] = error;
    return out;
  }
};

OfficialProbeState readOfficialProbeState()
{
  OfficialProbeState out;
  try {
    unitree::robot::g1::LocoClient loco;
    unitree::robot::b2::MotionSwitcherClient switcher;
    loco.SetTimeout(0.5F);switcher.SetTimeout(0.5F);loco.Init();switcher.Init();
    out.mode_code = switcher.CheckMode(out.form, out.mode);
    out.fsm_code = loco.GetFsmId(out.fsm);out.fsm_mode_code = loco.GetFsmMode(out.fsm_mode);
  } catch (const std::exception &error) {out.error = error.what();}
  return out;
}

}

int main(int argc, char **argv)
{
  bool initialized = false;
  try {
    const auto options = parseOptions(argc, argv);
    const Model model = Model::load(options.model_path, options.end_effector);
    const bool needs_gravity = options.end_effector == "inspire_dfq" &&
                               !options.probe_only && !options.release_and_exit;
    std::optional<ArmGravity> gravity;
    if (needs_gravity) {
      try {
        if (options.gravity_urdf.empty()) throw std::invalid_argument("--gravity-urdf is missing");
        gravity.emplace(ArmGravity::load(options.gravity_urdf, model));
      } catch (const std::exception &error) {
        std::fprintf(stderr, "g1_arm_sdk: DFQ gravity unavailable: %s\n", error.what());
      }
    }
    ArmLease lease;
    // --release-and-exit is an operator action that works without the service socket.
    std::unique_ptr<UnixDatagramReceiver> receiver;
    if (!options.release_and_exit && !options.probe_only)
      receiver = std::make_unique<UnixDatagramReceiver>(options.socket_path);
    std::signal(SIGINT, stopHandler); std::signal(SIGTERM, stopHandler);
    ChannelFactory::Instance()->Init(options.domain_id, options.network_interface);
    initialized = true;

    ArmOutletCore core(model, options.admission_mode, ArmControllerPolicy::RegularReserved);
    std::mutex mutex;
    Feedback feedback;
    feedback.gravity_required = needs_gravity;
    std::array<double,4> pelvis_attitude{};
    Conditions conditions;
    std::uint8_t mode_pr = 0, mode_machine = 0;
    ArmProbeLowState probe_lowstate;
    NativeBodyClock native_body_clock;
    // Handheld activity as this process sees it, independent of the navigation outlet.
    ManualGate gate(1, true);

    auto state = std::make_unique<ChannelSubscriber<LowState_>>(options.state_topic);
    state->InitChannel([&](const void *data) {
      const auto &message = *static_cast<const LowState_ *>(data);
      const auto remote = decodeG1Remote(message.wireless_remote());
      const bool crc_ok = message.crc() == unitreeCrc32(message);
      const auto now = steadyNs();
      std::lock_guard<std::mutex> guard(mutex);
      if (options.probe_only) {
        ArmProbeLowStateSnapshot sample;
        sample.tick = message.tick();sample.mode_pr = message.mode_pr();sample.mode_machine = message.mode_machine();
        for (int i = 0; i < kJoints; ++i) sample.q[i] = message.motor_state()[model.firstMotor() + i].q();
        for (int i = 0; i < 12; ++i) sample.leg_q[i] = message.motor_state()[i].q();
        probe_lowstate.accept(sample, crc_ok, now);
      }
      // Preserve the last complete valid observation on duplicates/corruption.
      // Its original timestamp still expires normally; rejected packets grant
      // neither fresh joint data nor LowState handheld priority.
      if (!crc_ok || !native_body_clock.accept(message.tick(), now)) return;
      for (int i = 0; i < kJoints; ++i) {
        feedback.q[i] = message.motor_state()[model.firstMotor() + i].q();
        feedback.dq[i] = message.motor_state()[model.firstMotor() + i].dq();
        feedback.tau_est[i] = message.motor_state()[model.firstMotor() + i].tau_est();
      }
      feedback.body_seen = true;
      for (int i = 0; i < 12; ++i) {
        feedback.leg_q[i] = message.motor_state()[i].q();
        feedback.leg_dq[i] = message.motor_state()[i].dq();
      }
      for (int i = 0; i < 3; ++i) {
        feedback.imu_rpy[i] = message.imu_state().rpy()[i];
        feedback.imu_gyro[i] = message.imu_state().gyroscope()[i];
      }
      const auto &quat = message.imu_state().quaternion();
      std::copy(quat.begin(), quat.end(), pelvis_attitude.begin());
      feedback.seen = true; feedback.stamp_ns = now;
      mode_pr = message.mode_pr(); mode_machine = message.mode_machine();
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
    const auto marker_kind = marker.kind();
    const bool leftover = marker_kind != ArmMarkerKind::Missing;
    if (options.probe_only) {
      // This branch never reaches service requests, engage(), handback, or
      // marker mutation. A zero-weight write is still an SDK publication.
      Json::Value report;
      report["probe_only"] = true;report["topic"] = options.topic;
      report["admission_mode"] = options.admission_mode == ArmAdmissionMode::Integration ? "integration" : "qualified";
      report["motion_validated"] = false;report["hardware_execution_confirmed"] = false;
      report["robot_command_acceptance_confirmed"] = false;
      report["velocity_calls"] = 0;report["mode_change_calls"] = 0;
      report["requested_minimum_frames"] = options.probe_count;
      report["matched_subscribers"] = Json::Value();
      report["matched_subscribers_available"] = false;
      report["matched_subscribers_reason"] = "ChannelPublisher exposes no writer-status API in this SDK; count is unknown";
      report["before"] = Json::Value();report["after"] = Json::Value();
      std::string error;
      std::uint64_t attempted = 0;
      bool all_weights_zero = true, all_frame_crcs_valid = true, observed = false;
      ArmProbeLowStateSnapshot first_observation, last_observation;
      std::unique_ptr<ChannelPublisher<LowCmd_>> probe_publisher;
      const auto timeout_ns = 2000000000LL + static_cast<std::int64_t>(options.probe_count * 1e9 / model.control().rate_hz);
      ZeroWeightRelease probe(steadyNs(), timeout_ns + 2000000000LL, armProbeMinimumFrames(options.probe_count));
      bool read_before = false;
      if (leftover) error = "arm_marker_present_operator_handback_required";
      else {
        const auto before = readOfficialProbeState();read_before = true;report["before"] = before.json();
        if (!before.valid()) error = "official_state_before_not_ai_802_mode0";
        else {
          // Same publisher class and frame builder as the normal arm outlet.
          probe_publisher = std::make_unique<ChannelPublisher<LowCmd_>>(options.topic);
          probe_publisher->InitChannel();
          auto next_probe = std::chrono::steady_clock::now();
          while (!probe.done() && !probe.failed() && error.empty()) {
            auto now = steadyNs();
            ArmProbeLowStateSnapshot current;
            bool fresh = false;
            {
              std::lock_guard<std::mutex> guard(mutex);
              now = steadyNs();
              current = probe_lowstate.snapshot();fresh = probe_lowstate.fresh(now);
            }
            for (const auto q : current.q) fresh = fresh && std::isfinite(q) && std::abs(q) <= 6.3;
            const auto step = probe.next(now, fresh);
            if (!running.load(std::memory_order_acquire)) error = "operator_signal";
            else if (step.publish) {
              Output zero;
              zero.publish = true;zero.q = current.q;zero.weight = step.weight;zero.native_pd = true;
              const auto command = armCommand(model, zero, current.mode_pr, current.mode_machine);
              const bool zero_weight = command.motor_cmd()[model.weightMotor()].q() == 0.0F;
              const bool valid_crc = command.crc() == unitreeCrc32(command);
              all_weights_zero = all_weights_zero && zero_weight;
              all_frame_crcs_valid = all_frame_crcs_valid && valid_crc;
              if (!zero_weight || !valid_crc) error = "invalid_zero_weight_probe_frame";
              else {
                if (!observed) {
                  first_observation = current;observed = true;
                  report["mode_pr"] = current.mode_pr;report["mode_machine"] = current.mode_machine;
                }
                ++attempted;
                const bool sent = probe_publisher->Write(command);probe.wrote(steadyNs(), sent);
                if (!sent) error = "arm_sdk_publish_failed";
              }
            }
            if (probe.failed() && error.empty())
              error = probe.successes() == 0 ? "fresh_crc_valid_lowstate_unavailable" : "probe_lowstate_lost_or_timed_out";
            if (!probe.done() && !probe.failed() && error.empty()) {
              next_probe += period;
              if (next_probe < std::chrono::steady_clock::now()) next_probe = std::chrono::steady_clock::now();
              std::this_thread::sleep_until(next_probe);
            }
          }
        }
      }
      // Freeze diagnostics at probe completion, before the after-RPC delay can
      // hide the transient that caused a failure by receiving newer packets.
      {
        std::lock_guard<std::mutex> guard(mutex);
        const auto age = probe_lowstate.ageNs(steadyNs());
        Json::Value diagnostics;
        diagnostics["last_fresh_age_s"] = age < 0 ? -1.0 : age * 1e-9;
        diagnostics["last_crc_ok"] = probe_lowstate.lastCrcOk();
        diagnostics["last_tick_accepted"] = probe_lowstate.lastTickAccepted();
        diagnostics["received"] = Json::UInt64(probe_lowstate.received());
        diagnostics["accepted"] = Json::UInt64(probe_lowstate.accepted());
        diagnostics["crc_rejected"] = Json::UInt64(probe_lowstate.crcRejected());
        diagnostics["tick_rejected"] = Json::UInt64(probe_lowstate.tickRejected());
        diagnostics["last_accepted_tick"] = probe_lowstate.snapshot().tick;
        report["lowstate_at_probe_exit"] = diagnostics;
      }
      if (read_before) {
        const auto after = readOfficialProbeState();report["after"] = after.json();
        if (!after.valid() && error.empty()) error = "official_state_after_not_ai_802_mode0";
      }
      {
        std::lock_guard<std::mutex> guard(mutex);last_observation = probe_lowstate.snapshot();
      }
      if (observed) {
        Json::Value upper_delta(Json::arrayValue), leg_delta(Json::arrayValue);
        double maximum_upper = 0, maximum_leg = 0;
        for (int i = 0; i < kJoints; ++i) {
          const double delta = last_observation.q[i] - first_observation.q[i];upper_delta.append(delta);
          maximum_upper = std::max(maximum_upper, std::abs(delta));
        }
        for (int i = 0; i < 12; ++i) {
          const double delta = last_observation.leg_q[i] - first_observation.leg_q[i];leg_delta.append(delta);
          maximum_leg = std::max(maximum_leg, std::abs(delta));
        }
        report["observed_joint_delta_12_28_rad"] = upper_delta;report["observed_leg_delta_0_11_rad"] = leg_delta;
        report["observed_max_upper_delta_rad"] = maximum_upper;report["observed_max_leg_delta_rad"] = maximum_leg;
        report["observation_note"] = "Joint differences are observations only, not evidence of executing an arm command";
      }
      report["write_attempts"] = Json::UInt64(attempted);report["write_returned_true"] = probe.successes();
      report["successful_publication_span_s"] = probe.publicationSpanNs() * 1e-9;
      report["all_published_weights_zero"] = all_weights_zero;
      report["generated_frame_crcs_valid"] = attempted > 0 && all_frame_crcs_valid;
      report["sdk_call_validated"] = error.empty() && probe.done() && all_weights_zero && all_frame_crcs_valid;
      report["ok"] = report["sdk_call_validated"];
      report["validation_scope"] = "real ChannelPublisher::Write calls on rt/arm_sdk only; no robot acceptance or motion confirmation";
      if (!error.empty()) report["error"] = error;
      std::puts(compactJson(report).c_str());
      remote.reset();state.reset();probe_publisher.reset();
      ChannelFactory::Instance()->Release();
      return report["ok"].asBool() ? 0 : 1;
    }
    if (leftover) marker.adopt();
    if (leftover && !options.release_and_exit)
      throw std::runtime_error("operator handback required; marker retained; arm publisher not created");
    auto publisher = std::make_unique<ChannelPublisher<LowCmd_>>(options.topic);
    publisher->InitChannel();
    if (options.release_and_exit) {
      if (!leftover) marker.set(true, true);
      ZeroWeightRelease handback(steadyNs());
      auto next_release = std::chrono::steady_clock::now();
      while (!handback.done() && !handback.failed()) {
        const auto now = steadyNs();
        Feedback current;
        std::uint8_t current_pr = 0, current_machine = 0;
        {
          std::lock_guard<std::mutex> guard(mutex);
          current = feedback; current_pr = mode_pr; current_machine = mode_machine;
        }
        bool fresh = current.seen && now >= current.stamp_ns && now - current.stamp_ns <= 100000000LL;
        for (const auto q : current.q) fresh = fresh && std::isfinite(q) && std::abs(q) <= 6.3;
        const auto step = handback.next(now, fresh);
        if (step.publish) {
          Output zero;zero.publish = true;zero.q = current.q;zero.weight = step.weight;zero.native_pd = true;
          const auto command = armCommand(model, zero, current_pr, current_machine);
          const bool sent = publisher->Write(command);
          handback.wrote(steadyNs(), sent);
        }
        if (!handback.done() && !handback.failed()) {
          next_release += period;
          if (next_release < std::chrono::steady_clock::now()) next_release = std::chrono::steady_clock::now();
          std::this_thread::sleep_until(next_release);
        }
      }
      if (handback.done()) {
        marker.set(false);
        std::fprintf(stderr, "g1_arm_sdk: %d zero-weight frames published for at least .22s; hardware handback is not confirmed\n",
                     handback.successes());
      } else std::fprintf(stderr, "g1_arm_sdk: %s\n", handback.error());
      remote.reset(); state.reset(); publisher.reset();
      ChannelFactory::Instance()->Release();
      return handback.done() ? 0 : 1;
    }
    OfficialArmIkClient corrections(options.ik_socket, options.end_effector);
    std::string reported;
    auto next = std::chrono::steady_clock::now();
    bool stopping = false;
    while (true) {
      auto now = steadyNs();
      const auto arm_state = core.state(); // state mutations are serialized on this service loop
      const bool controlling = arm_state == ArmOutletCore::State::Holding || arm_state == ArmOutletCore::State::Moving;
      status_client.query(now, controlling && running.load(std::memory_order_acquire) ?
                          ArmActivity::Controlling : ArmActivity::Inactive);
      IpcStatus outlet_status;
      const bool have_status = status_client.receive(outlet_status);
      Output output;
      std::uint8_t output_machine = 0;
      {
        std::lock_guard<std::mutex> guard(mutex);
        now = steadyNs();
        if (have_status) applyStatus(outlet_status, outlet_status.monotonic_ns, conditions);
        gate.tick(now);
        conditions.takeover = !gate.ready(now);
        const bool exiting = !running.load(std::memory_order_acquire);
        if (exiting && !stopping) {
          stopping = true; core.shutdown(wallNs());
        }
        if (needs_gravity) {
          const bool fresh = feedback.seen && now >= feedback.stamp_ns &&
            (now - feedback.stamp_ns) * 1e-9 <= model.control().lowstate_hold_s;
          bool finite_feedback = true;
          for (int i = kWaist; i < kJoints; ++i)
            finite_feedback = finite_feedback && std::isfinite(feedback.dq[i]) && std::isfinite(feedback.tau_est[i]);
          feedback.gravity_valid = gravity && fresh && finite_feedback &&
            gravity->compute(feedback.q, pelvis_attitude, feedback.gravity_tau);
          if (!feedback.gravity_valid) feedback.gravity_tau = Config{};
        }
        if (auto done = corrections.takeResult())
          core.submitCorrection(done->job, done->plan, feedback, conditions, now, wallNs());
        output = core.tick(feedback, conditions, now, wallNs());
        if (auto job = core.takeCorrectionJob()) corrections.submit(std::move(*job));
        if (core.handbackUnconfirmed())
          throw std::runtime_error("arm handback publication unconfirmed; operator handback required; marker retained");
        marker.set(core.holdsArms());
        output_machine = mode_machine;
        const std::string line = std::string(core.stateName()) + (core.fault().empty() ? "" : " fault=" + core.fault());
        if (line != reported) {std::fprintf(stderr, "g1_arm_sdk: %s\n", line.c_str()); reported = line;}
      }
      if (output.publish) {
        const auto command = armCommand(model, output, 0, output_machine);
        const bool sent = publisher->Write(command);
        {
          std::lock_guard<std::mutex> guard(mutex);
          core.publicationResult(output, sent, steadyNs(), wallNs());
        }
        if (!sent) std::fprintf(stderr, "g1_arm_sdk: arm command not published\n");
      }
      if (stopping && !output.publish) break;
      next += period;
      const auto wait = std::chrono::duration_cast<std::chrono::milliseconds>(next - std::chrono::steady_clock::now());
      if (wait.count() < -200) next = std::chrono::steady_clock::now();  // never burst after a stall
      if (receiver) serveRequests(receiver->fd(), static_cast<int>(std::max<long>(0, wait.count())), core, mutex,
                                  feedback, conditions);
      std::this_thread::sleep_until(next);
    }
    // Subscribers own callbacks capturing local state: destroy them first.
    remote.reset(); state.reset(); publisher.reset();
    ChannelFactory::Instance()->Release();
    return 0;
  } catch (const std::exception &error) {
    std::fprintf(stderr, "g1_arm_sdk: %s\n", error.what());
    if (initialized) ChannelFactory::Instance()->Release();
    return 1;
  }
}
