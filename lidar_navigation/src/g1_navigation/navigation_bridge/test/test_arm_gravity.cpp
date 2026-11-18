#include "navigation_bridge/arm_gravity.hpp"

#include <cassert>
#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>
#include <unistd.h>

using namespace navigation_bridge::arm;

namespace {

std::string testModel(const Model &model)
{
  std::ostringstream xml;
  xml << R"(<robot name="g1_29dof_rev_1_0_with_inspire_hand_DFQ"><link name="pelvis"/>)";
  for (int i = 0; i < kJoints; ++i) {
    const auto &name = model.jointName(i);
    const std::string parent = i == 0 ? "pelvis" :
      model.jointName(i == kWaist || i == kWaist+kArm ? kWaist-1 : i-1) + "_link";
    xml << "<link name=\"" << name << "_link\"/><joint name=\"" << name
        << "_joint\" type=\"revolute\"><parent link=\"" << parent
        << "\"/><child link=\"" << name << "_link\"/><axis xyz=\"0 1 0\"/>"
        << R"(<limit lower="-3" upper="3" velocity="2" effort="100"/></joint>)";
  }
  for (int side = 0; side < 2; ++side) {
    const std::string hand = side == 0 ? "L_hand_base_link" : "R_hand_base_link";
    const auto &wrist = model.jointName(kWaist+(side+1)*kArm-1);
    xml << "<link name=\"" << hand
        << R"("><inertial><origin xyz="0.5 0 0"/><mass value=")" << (side+1)
        << R"("/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>)"
        << "<joint name=\"" << hand << "_joint\" type=\"fixed\"><parent link=\""
        << wrist << "_link\"/><child link=\"" << hand << R"("/><origin xyz="0.5 0 0"/></joint>)";
  }
  xml << "</robot>";
  return xml.str();
}

void near(double value, double expected)
{
  assert(std::abs(value - expected) < 1e-9);
}

}  // namespace

int main(int argc, char **argv)
{
  assert(argc == 2 || argc == 3);
  const auto model = Model::load(argv[1], "inspire_dfq");
  char path[] = "/tmp/g1_gravity_test_XXXXXX";
  const int fd = mkstemp(path);
  assert(fd >= 0);
  close(fd);
  std::ofstream(path) << testModel(model);
  const auto gravity = ArmGravity::load(path, model);
  unlink(path);

  Config q{}, tau{};
  assert(gravity.compute(q, {1, 0, 0, 0}, tau));
  for (int i = 0; i < kWaist; ++i) near(tau[i], 0.0);
  for (int i = kWaist; i < kWaist+kArm; ++i) near(tau[i], -9.80665);
  for (int i = kWaist+kArm; i < kJoints; ++i) near(tau[i], -2*9.80665);

  // Both the measured waist and the pelvis attitude can change the moment arm.
  q[2] = std::acos(-1) / 2;
  assert(gravity.compute(q, {1, 0, 0, 0}, tau));
  for (const double torque : tau) near(torque, 0.0);
  q.fill(0.0);
  assert(gravity.compute(q, {std::sqrt(0.5), 0, std::sqrt(0.5), 0}, tau));
  for (const double torque : tau) near(torque, 0.0);

  assert(!gravity.compute(q, {0, 0, 0, 0}, tau));
  q[0] = std::numeric_limits<double>::quiet_NaN();
  assert(!gravity.compute(q, {1, 0, 0, 0}, tau));

  if (argc == 3) {
    const auto official = ArmGravity::load(argv[2], model);
    q = {0.035, -0.055, 0.1, 0.31, 0.2, 0.05, 1.01, 0.11, -0.05, 0.02,
         0.29, -0.19, -0.03, 0.99, -0.16, 0.06, 0.02};
    // Pinocchio computeGeneralizedGravity on the pinned Unitree DFQ model with
    // neutral fingers and g_pelvis = R_world_pelvis.transpose() * (0, 0, -9.80665).
    constexpr Config upright{
      0, 0, 0,
      1.40713663028, 1.13142460203, 0.21842753786, -0.20443233360,
      -0.00583802525, -0.09438388259, 0.04639652119,
      1.27295939477, -1.69568331379, -0.32718885068, -0.22579438543,
      -0.00526212179, -0.04784751591, -0.06173036869};
    constexpr Config tilted{
      0, 0, 0,
      -2.17346826546, 2.24570023320, 0.41026965810, -1.20677227174,
      -0.01437829118, -0.31522970069, 0.10077002842,
      -2.21687383266, -0.19652070891, 0.01217169207, -1.20984563466,
      0.00889535996, -0.30435639762, -0.01534072472};
    assert(official.compute(q, {1, 0, 0, 0}, tau));
    for (int i = 0; i < kJoints; ++i) near(tau[i], upright[i]);
    assert(official.compute(q, {0.94, 0.168, -0.237, 0.178}, tau));
    for (int i = 0; i < kJoints; ++i) near(tau[i], tilted[i]);

    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 10000; ++i) assert(official.compute(q, {1, 0, 0, 0}, tau));
    std::cout << "10000 gravity updates in "
              << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
              << " seconds\n";
  }
}
