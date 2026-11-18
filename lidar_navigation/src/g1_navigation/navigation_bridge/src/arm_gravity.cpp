#include "navigation_bridge/arm_gravity.hpp"

#include <functional>
#include <urdf_parser/urdf_parser.h>

namespace navigation_bridge::arm {
namespace {

constexpr std::size_t kMaxSegments = 128;
constexpr double kGravity = 9.80665;

Vec3 xyz(const urdf::Vector3 &v) {return {v.x, v.y, v.z};}

bool finite(const Vec3 &v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

Vec3 cross(const Vec3 &a, const Vec3 &b)
{
  return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}

struct Frame {
  Vec3 origin;
  Mat3 rotation;
};

}  // namespace

ArmGravity ArmGravity::load(const std::string &path, const Model &motion_model)
{
  const auto urdf_model = urdf::parseURDFFile(path);
  if (!urdf_model || urdf_model->getName() != "g1_29dof_rev_1_0_with_inspire_hand_DFQ" ||
      !urdf_model->getRoot() || urdf_model->getRoot()->name != "pelvis")
    throw std::runtime_error("Invalid G1 Inspire DFQ gravity URDF: " + path);

  const auto checkHand = [&](const char *link_name, const char *wrist_name) {
    const auto hand = urdf_model->getLink(link_name);
    if (!hand || !hand->parent_joint || hand->parent_joint->parent_link_name != wrist_name ||
        hand->parent_joint->type != urdf::Joint::FIXED || !hand->inertial || !(hand->inertial->mass > 0))
      throw std::runtime_error("Missing or invalid gravity URDF attachment " + std::string(link_name));
  };
  checkHand("L_hand_base_link", "left_wrist_yaw_link");
  checkHand("R_hand_base_link", "right_wrist_yaw_link");

  std::map<std::string,int> motors;
  for (int i = 0; i < kJoints; ++i) motors.emplace(motion_model.jointName(i) + "_joint", i);
  std::array<bool,kJoints> seen{};
  ArmGravity result;
  result.segments_.emplace_back();  // The URDF root is the SDK pelvis frame.
  std::function<void(const urdf::LinkConstSharedPtr &, std::size_t)> visit;
  visit = [&](const urdf::LinkConstSharedPtr &parent, std::size_t parent_index) {
    for (const auto &child : parent->child_links) {
      const auto &joint = child->parent_joint;
      const auto motor = motors.find(joint->name);
      auto ancestors = result.segments_[parent_index].arm_ancestors;
      // The legs and head cannot affect arm torques. Keep fixed attachments and
      // every inertial descendant of the arm, including the DFQ finger links.
      if (motor == motors.end() && ancestors.empty() && joint->type != urdf::Joint::FIXED)
        continue;
      if (result.segments_.size() >= kMaxSegments)
        throw std::runtime_error("Too many segments in the gravity URDF");
      Segment segment;
      segment.parent = parent_index;
      const auto &pose = joint->parent_to_joint_origin_transform;
      segment.origin = xyz(pose.position);
      const auto &quaternion = pose.rotation;
      const double norm = std::hypot(std::hypot(quaternion.w, quaternion.x),
                                    std::hypot(quaternion.y, quaternion.z));
      if (!finite(segment.origin) || !std::isfinite(norm) || norm < 0.9 || norm > 1.1)
        throw std::runtime_error("Invalid gravity URDF joint transform " + joint->name);
      segment.rotation = quatMatrix(quaternion.w, quaternion.x, quaternion.y, quaternion.z);
      if (motor != motors.end()) {
        segment.motor = motor->second;
        segment.axis = xyz(joint->axis);
        if (seen[segment.motor] || joint->type != urdf::Joint::REVOLUTE ||
            !finite(segment.axis) || std::abs(segment.axis.norm() - 1.0) > 1e-5)
          throw std::runtime_error("Invalid gravity URDF motor joint " + joint->name);
        seen[segment.motor] = true;
        if (segment.motor >= kWaist) ancestors.push_back(segment.motor);
      } else if (joint->type != urdf::Joint::FIXED) {
        if (joint->type != urdf::Joint::REVOLUTE || !joint->limits ||
            !std::isfinite(joint->limits->lower) || !std::isfinite(joint->limits->upper) ||
            joint->limits->lower > 0.0 || joint->limits->upper < 0.0 ||
            (joint->mimic && joint->mimic->offset != 0.0))
          throw std::runtime_error("Invalid neutral gravity URDF finger joint " + joint->name);
      }
      segment.arm_ancestors = std::move(ancestors);
      if (!segment.arm_ancestors.empty() && child->inertial) {
        segment.mass = child->inertial->mass;
        segment.com = xyz(child->inertial->origin.position);
        if (!std::isfinite(segment.mass) || !(segment.mass > 0.0) || !finite(segment.com))
          throw std::runtime_error("Invalid gravity URDF inertia " + child->name);
      }
      const std::size_t index = result.segments_.size();
      result.segments_.push_back(std::move(segment));
      visit(child, index);
    }
  };
  visit(urdf_model->getRoot(), 0);
  if (!std::all_of(seen.begin(), seen.end(), [](bool found) {return found;}))
    throw std::runtime_error("Gravity URDF is missing SDK waist or arm motor joints");
  return result;
}

bool ArmGravity::compute(const Config &q, const std::array<double,4> &pelvis_attitude, Config &tau) const
{
  tau = Config{};
  if (!std::all_of(q.begin(), q.end(), [](double value) {
        return std::isfinite(value) && std::abs(value) <= 6.3;
      })) return false;
  const auto [w, x, y, z] = pelvis_attitude;
  const double norm = std::hypot(std::hypot(w, x), std::hypot(y, z));
  if (!std::isfinite(norm) || norm < 0.9 || norm > 1.1) return false;

  const Vec3 gravity = quatMatrix(w, x, y, z).inverse({0, 0, -kGravity});
  std::array<Frame,kMaxSegments> frames{};
  std::array<Vec3,kJoints> origins{}, axes{};
  for (std::size_t index = 1; index < segments_.size(); ++index) {
    const auto &segment = segments_[index];
    const auto &parent = frames[segment.parent];
    auto &frame = frames[index];
    frame.origin = parent.origin + parent.rotation * segment.origin;
    frame.rotation = parent.rotation * segment.rotation;
    if (segment.motor >= 0) {
      origins[segment.motor] = frame.origin;
      axes[segment.motor] = frame.rotation * segment.axis;
      frame.rotation = frame.rotation * axisRotation(segment.axis, q[segment.motor]);
    }
    if (segment.mass == 0.0) continue;
    const Vec3 com = frame.origin + frame.rotation * segment.com;
    const Vec3 weight = gravity * segment.mass;
    // Compensate only the rotational moment of the link about its driving arm axes.
    for (const int motor : segment.arm_ancestors)
      tau[motor] -= axes[motor].dot(cross(com - origins[motor], weight));
  }
  return std::all_of(tau.begin(), tau.end(), [](double value) {return std::isfinite(value);});
}

}  // namespace navigation_bridge::arm
