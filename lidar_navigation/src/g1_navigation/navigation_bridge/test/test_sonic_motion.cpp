#include "navigation_bridge/sonic_motion.hpp"

#include <cassert>
#include <iostream>

namespace sonic = navigation_bridge::sonic;
namespace manual = navigation_bridge::manual;

int main()
{
  constexpr std::int64_t start = 1000000000;
  const manual::Outlet outlet{true, true, true, false, false, false};
  sonic::Pose odom{1, 2, sonic::kPi / 2, 0, 0, start};
  Json::Value request(Json::objectValue);
  request["owner_id"] = "owner";
  request["request_id"] = "first";
  Json::Value segment(Json::objectValue);
  segment["forward_m"] = .4;
  segment["left_m"] = 0.;
  segment["turn_rad"] = 0.;
  segment["speed_m_s"] = .25;
  segment["turn_speed_rad_s"] = .4;
  request["segments"].append(segment);
  segment["forward_m"] = 0.;
  segment["left_m"] = .3;
  request["segments"].append(segment);
  sonic::RelativeStep step;
  bool handoff_called = false;
  auto malformed = request;
  malformed["segments"][0]["speed_m_s"] = -0.25;
  const auto fail_handoff = [&handoff_called] {handoff_called = true; return false;};
  assert(!step.submit(malformed, odom, outlet, start, start, fail_handoff)["accepted"].asBool());
  assert(!handoff_called);
  assert(step.submit(request, odom, outlet, start, start, fail_handoff)["error"].asString() ==
    "navigation_velocity_handoff_unconfirmed");
  assert(handoff_called && !step.active());
  assert(step.submit(request, odom, outlet, start, start)["accepted"].asBool());
  assert(step.submit(request, odom, outlet, start, start)["replayed"].asBool());
  auto command = step.tick(odom, outlet, start, start);
  assert(command && command->x > 0 && std::abs(command->y) < 1e-9);
  odom.y = 2.4;
  odom.received += 100000000;
  command = step.tick(odom, outlet, odom.received, odom.received);
  assert(command && command->y > 0 && std::abs(command->x) < 1e-9);
  odom.x = .7;
  odom.received += 100000000;
  command = step.tick(odom, outlet, odom.received, odom.received);
  assert(command && command->x == 0 && command->y == 0 && step.active());
  odom.received += 260000000;
  step.tick(odom, outlet, odom.received, odom.received);
  const auto receipt = step.query("first");
  assert(!step.active() && receipt["status"].asString() == "finished");
  assert(std::abs(receipt["measured_displacement"]["forward_m"].asDouble() - .4) < 1e-9);
  assert(std::abs(receipt["measured_displacement"]["left_m"].asDouble() - .3) < 1e-9);
  request["request_id"] = "stale";
  assert(step.submit(request, odom, outlet, odom.received, odom.received)["ok"].asBool());
  const auto stale = odom.received + 300000000;
  command = step.tick(odom, outlet, stale, stale);
  assert(command && command->x == 0 && command->yaw == 0);
  assert(step.query("stale")["reason"].asString() == "direct_odometry_stale");
  assert(!step.submit(request, odom, outlet, stale, stale)["ok"].asBool() ||
    step.query("stale")["status"].asString() == "interrupted");
  request["request_id"] = "cancelled";
  step.cancel("owner", "cancelled", "stop", stale);
  assert(!step.submit(request, odom, outlet, stale, stale)["accepted"].asBool());
  std::cout << "SONIC measured relative motion, stale feedback and tombstones passed\n";
}
