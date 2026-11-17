#include "navigation_bridge/loco_sink.hpp"
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace navigation_bridge;
namespace
{
int checks = 0;
void check(bool ok, const char *message)
{
  ++checks;
  if (!ok) {std::cerr << message << '\n'; std::exit(1);}
}
bool near(double a, double b) {return std::abs(a - b) < 1e-6;}
struct Sent {float vx, vy, omega, duration;};
struct FakeApi final : LocoApi
{
  std::vector<Sent> sent;
  int polls{0};
  int velocity_code{0}, fsm_code{0}, mode_code{0};
  int fsm_id{500}, fsm_mode{0};
  std::string name{"ai"};
  int setVelocity(float vx, float vy, float omega, float duration_s) override
  {
    sent.push_back({vx, vy, omega, duration_s});
    return velocity_code;
  }
  int fsm(int &id, int &mode) override {id = fsm_id; mode = fsm_mode; return fsm_code;}
  int mode(std::string &out) override {++polls; out = name; return mode_code;}
};
constexpr std::int64_t kMs = 1000000;
OutletAxes axes(float lx, float ly, float rx)
{
  OutletAxes value; value.lx = lx; value.ly = ly; value.rx = rx; return value;
}
}

int main()
{
  LocoConfig config;
  config.forward_speed_mps = 0.6; config.backward_speed_mps = 0.4;
  config.lateral_speed_mps = 0.3; config.yaw_speed_rad_s = 0.8;
  check(validLocoConfig(config), "default configuration is valid");
  LocoConfig bad = config; bad.command_duration_s = 0.01;
  check(!validLocoConfig(bad), "a command must outlive the send period");
  bad = config; bad.walking_fsm_ids.clear();
  check(!validLocoConfig(bad), "at least one walking state is required");
  check(config.arm_only_fsm_ids.empty() && config.arm_only_fsm_modes == std::vector<int>{0},
        "stationary arm support is disabled by default and restricted to submode zero");
  bad = config; bad.arm_only_fsm_ids = {802}; bad.arm_only_fsm_modes.clear();
  check(!validLocoConfig(bad), "an enabled arm-only state needs explicit submodes");
  bad = config; bad.arm_only_fsm_ids = {802}; bad.walking_fsm_ids.push_back(802);
  check(!validLocoConfig(bad), "walking and arm-only state allowlists must not overlap");

  // Axes to body velocity: linear without a deadband, signs of the handheld.
  auto v = decodeAxes(axes(0, 1, 0), config);
  check(near(v.vx, 0.6) && near(v.vy, 0) && near(v.omega, 0), "full forward");
  v = decodeAxes(axes(0, -0.5F, 0), config);
  check(near(v.vx, -0.2), "backward uses its own limit");
  v = decodeAxes(axes(1, 0, 0), config);
  check(near(v.vy, -0.3), "stick right moves right, which is negative vy");
  v = decodeAxes(axes(0, 0, -1), config);
  check(near(v.omega, 0.8), "stick left turns left, which is positive omega");
  LocoConfig banded = config; banded.deadband = 0.15;
  check(near(decodeAxis(0.15, 1, 1, 0.15), 0) && near(decodeAxis(0.575, 1, 1, 0.15), 0.5) &&
        near(decodeAxis(-1, 1, 0.6, 0.15), -0.6), "a deadband is undone exactly");
  check(near(decodeAxis(2.0, 1, 1, 0), 1) && near(decodeAxis(std::nan(""), 1, 1, 0), 0),
        "out-of-range and non-finite axes are bounded");

  constexpr std::int64_t t = 1000000000;
  {
    // Walking controller: the first step reports it, commands are streamed at the send rate.
    FakeApi api; LocoSink sink(config); LocoDriver driver(config);
    auto seen = driver.step(t, api, sink);
    check(seen && seen->walking && seen->state == ControllerState::Walking && seen->fsm_id == 500 &&
          seen->mode_name == "ai", "the first step reports a walking controller");
    check(api.sent.empty(), "nothing is sent before a command arrives");
    sink.write(axes(0, 1, 0));
    check(!driver.step(t + 10 * kMs, api, sink) && api.sent.size() == 1 && near(api.sent[0].vx, 0.6) &&
          near(api.sent[0].duration, 0.4), "the first command goes out at once with the watchdog duration");
    driver.step(t + 30 * kMs, api, sink);
    check(api.sent.size() == 1, "commands are not repeated faster than the send period");
    sink.write(axes(0, 0.5F, 0));
    driver.step(t + 61 * kMs, api, sink);
    check(api.sent.size() == 2 && near(api.sent[1].vx, 0.3), "the newest target is sent on the next period");
    driver.step(t + 112 * kMs, api, sink);
    check(api.sent.size() == 3, "an unchanged target is refreshed before it expires");

    // Stop: one short zero, then silence.
    sink.neutral();
    driver.step(t + 120 * kMs, api, sink);
    check(api.sent.size() == 4 && near(api.sent[3].vx, 0) && near(api.sent[3].duration, 0.2),
          "a stop sends one short zero velocity");
    driver.step(t + 200 * kMs, api, sink); driver.step(t + 400 * kMs, api, sink);
    check(api.sent.size() == 4, "after the stop nothing is sent, so the handheld is not overridden");
    sink.write(axes(0, 1, 0));
    driver.step(t + 410 * kMs, api, sink);
    check(api.sent.size() == 5, "a new command resumes sending immediately");

    // The controller is polled at its own period.
    check(api.polls == 1, "no poll inside the poll period");
    seen = driver.step(t + 510 * kMs, api, sink);
    check(seen && api.polls == 2, "polled again after the period");

    // The operator puts the controller into damping.
    api.fsm_id = 1;
    seen = driver.step(t + 1020 * kMs, api, sink);
    check(seen && !seen->walking && seen->state == ControllerState::NotWalking && seen->fsm_id == 1,
          "a non-walking state is reported");
    const auto count = api.sent.size();
    sink.write(axes(0, 1, 0));
    driver.step(t + 1100 * kMs, api, sink);
    check(api.sent.size() == count, "no velocity is sent to a controller that is not walking");
    sink.neutral();
    driver.step(t + 1110 * kMs, api, sink);
    check(api.sent.size() == count, "not even a zero is sent to a controller that is not walking");

    // The custom controller released the official mode.
    api.fsm_id = 500; api.name.clear();
    seen = driver.step(t + 1530 * kMs, api, sink);
    check(seen && !seen->walking && seen->state == ControllerState::Released, "a released controller is reported");
    api.name = "ai"; api.fsm_code = 7301;
    seen = driver.step(t + 2040 * kMs, api, sink);
    check(seen && seen->state == ControllerState::Released, "one failed poll keeps the last known state");
  }
  {
    // A released controller answers the mode query but its state machine does not.
    FakeApi api; api.name.clear(); api.fsm_code = 3102;
    LocoSink sink(config); LocoDriver driver(config);
    const auto seen = driver.step(t, api, sink);
    check(seen && seen->state == ControllerState::Released, "released is recognised without a state machine reply");
  }
  {
    // Unreachable services: reported after the failure limit, immediately at start.
    FakeApi api; api.mode_code = 3104;
    LocoSink sink(config); LocoDriver driver(config);
    auto seen = driver.step(t, api, sink);
    check(seen && !seen->walking && seen->state == ControllerState::Unreachable,
          "with no earlier knowledge a failed poll means unreachable");
    api.mode_code = 0;
    seen = driver.step(t + 510 * kMs, api, sink);
    check(seen && seen->walking, "the controller is seen once it answers");
    api.mode_code = 3104;
    seen = driver.step(t + 1020 * kMs, api, sink);
    check(seen && seen->walking, "first lost reply: still walking");
    seen = driver.step(t + 1530 * kMs, api, sink);
    check(seen && seen->walking, "second lost reply: still walking");
    seen = driver.step(t + 2040 * kMs, api, sink);
    check(seen && !seen->walking && seen->state == ControllerState::Unreachable,
          "the third consecutive lost reply stops the outlet");
    check(driver.pollFailures() == 4, "poll failures are counted");
  }
  {
    // Refused velocity commands force a fresh look at the controller.
    FakeApi api; LocoSink sink(config); LocoDriver driver(config);
    driver.step(t, api, sink);
    api.velocity_code = 7302;
    sink.write(axes(0, 1, 0));
    driver.step(t + 10 * kMs, api, sink); driver.step(t + 61 * kMs, api, sink);
    check(api.polls == 1, "two refusals are tolerated");
    driver.step(t + 112 * kMs, api, sink);
    const auto seen = driver.step(t + 120 * kMs, api, sink);
    check(seen && !seen->walking && seen->state == ControllerState::Unreachable && driver.sendFailures() == 3,
          "three refused commands stop the outlet even though the state machine looks fine");
  }
  {
    // Shutdown never leaves a velocity in effect.
    FakeApi api; LocoSink sink(config); LocoDriver driver(config);
    driver.step(t, api, sink);
    sink.write(axes(0, 1, 0));
    driver.step(t + 10 * kMs, api, sink);
    driver.finish(api, sink);
    check(api.sent.size() == 2 && near(api.sent[1].vx, 0), "finish sends a zero after a running command");
    FakeApi idle; LocoSink idle_sink(config); LocoDriver idle_driver(config);
    idle_driver.step(t, idle, idle_sink);
    idle_driver.finish(idle, idle_sink);
    check(idle.sent.empty(), "finish sends nothing when nothing was commanded");
  }
  {
    // Restricting modes within a walking state.
    LocoConfig strict = config; strict.walking_fsm_ids = {801}; strict.walking_fsm_modes = {0, 3};
    FakeApi api; api.fsm_id = 801; api.fsm_mode = 2;
    LocoSink sink(strict); LocoDriver driver(strict);
    auto seen = driver.step(t, api, sink);
    check(seen && seen->state == ControllerState::NotWalking, "a mode outside the configured set is not walking");
    api.fsm_mode = 3;
    seen = driver.step(t + 510 * kMs, api, sink);
    check(seen && seen->walking, "a configured mode is walking");
  }
  {
    // An unverified 802 must not acquire either walking or stationary arm capability.
    FakeApi api; api.fsm_id = 802;
    LocoSink sink(config); LocoDriver driver(config);
    const auto seen = driver.step(t, api, sink);
    check(seen && seen->state == ControllerState::NotWalking && !seen->walking,
          "802 remains unavailable without an explicit arm-only opt-in");
    sink.write(axes(0, 1, 0)); driver.step(t + 10 * kMs, api, sink);
    sink.neutral(); driver.finish(api, sink);
    check(api.sent.empty(), "unverified 802 receives neither motion nor shutdown zero velocity");
  }
  {
    LocoConfig stationary = config; stationary.arm_only_fsm_ids = {802};
    FakeApi api; api.fsm_id = 802;
    LocoSink sink(stationary); LocoDriver driver(stationary);
    auto seen = driver.step(t, api, sink);
    check(seen && seen->state == ControllerState::ArmsOnly && !seen->walking,
          "verified ai/802/0 has stationary arm capability, not walking capability");
    sink.write(axes(1, 1, 1)); driver.step(t + 10 * kMs, api, sink);
    sink.neutral(); driver.step(t + 20 * kMs, api, sink);
    sink.neutral(); driver.finish(api, sink);
    check(api.sent.empty(), "arms-only never sends velocity, including neutral and shutdown");
    api.fsm_mode = 1;
    seen = driver.step(t + 510 * kMs, api, sink);
    check(seen && seen->state == ControllerState::NotWalking && !seen->walking,
          "an unverified 802 submode has no arm capability");
    api.fsm_mode = 0; api.name = "normal";
    seen = driver.step(t + 1020 * kMs, api, sink);
    check(seen && seen->state == ControllerState::NotWalking,
          "arm-only requires the ai controller mode name");
    api.name = "ai"; api.fsm_id = 803;
    seen = driver.step(t + 1530 * kMs, api, sink);
    check(seen && seen->state == ControllerState::NotWalking,
          "an unverified neighbouring state cannot use stationary arm support");
    api.fsm_id = 802;
    seen = driver.step(t + 2040 * kMs, api, sink);
    check(seen && seen->state == ControllerState::ArmsOnly, "a verified arm-only state returns");
    api.mode_code = 3104;
    seen = driver.step(t + 2550 * kMs, api, sink);
    check(seen && seen->state == ControllerState::Unreachable && !seen->walking,
          "the first lost mode RPC immediately revokes stationary arm capability");
    driver.step(t + 3060 * kMs, api, sink);
    seen = driver.step(t + 3570 * kMs, api, sink);
    check(seen && seen->state == ControllerState::Unreachable && !seen->walking,
          "stationary arm capability stays revoked during further RPC failures");
    check(api.sent.empty(), "a lost arm-only controller never triggers a velocity command");
    api.mode_code = 0;
    seen = driver.step(t + 4080 * kMs, api, sink);
    check(seen && seen->state == ControllerState::ArmsOnly && !seen->walking,
          "only a successful current mode and FSM poll restores stationary capability");
    api.fsm_code = 7301;
    seen = driver.step(t + 4590 * kMs, api, sink);
    check(seen && seen->state == ControllerState::Unreachable && !seen->walking,
          "the first lost FSM RPC also immediately revokes stationary arm capability");
    api.fsm_code = 0;
    seen = driver.step(t + 5100 * kMs, api, sink);
    driver.step(t + 5110 * kMs, api, sink); sink.neutral(); driver.finish(api, sink);
    check(seen && seen->state == ControllerState::ArmsOnly && !seen->walking && api.sent.empty(),
          "recovered stationary capability never replays a queued body command or shutdown zero");
  }
  {
    // Resume can clear an explicit arm pause, but never opens body velocity.
    LocoConfig stationary = config; stationary.arm_only_fsm_ids = {802};
    FakeApi api; api.fsm_id = 802;
    LocoSink sink(stationary); LocoDriver driver(stationary);
    OutletCore outlet(300, true, sink, 0.2, SinkKind::Loco, true);
    const auto seen = driver.step(t, api, sink);
    outlet.observe(seen->walking, seen->fsm_id, seen->fsm_mode, seen->state);
    IpcCommand operation; operation.kind = IpcKind::Pause;
    IpcStatus reply;
    outlet.packet(operation, t, reply);
    operation.kind = IpcKind::Resume;
    outlet.packet(operation, t + kMs, reply);
    check((reply.flags & OperationAccepted) && (reply.flags & Holding) && !(reply.flags & Ready) &&
          !(reply.flags & Paused), "an explicit arms-only resume clears pause while velocity stays held");
    IpcCommand movement; movement.sequence = 1; movement.ly = 1;
    outlet.packet(movement, t + 2 * kMs, reply); outlet.flush(t + 2 * kMs);
    driver.step(t + 10 * kMs, api, sink); driver.finish(api, sink);
    check(api.sent.empty(), "paused and resumed stationary arm mode still sends zero velocity RPCs");
  }
  std::cout << "loco_sink checks=" << checks << "\n";
}
