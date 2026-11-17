#pragma once
// Forward kinematics of the G1 waist and arms and the body volumes the arms stay
// out of. Constants come from g1_arm_model.json, shared with the model-side
// planner (vln_demo/agent_harness/arm_kinematics.py): both sample and measure
// the same way, and one fixture pins the two implementations to the same numbers.
//
// Frame: the pelvis, +x forward, +y left, +z up. A configuration is 17 joint
// angles in motor order: waist yaw, roll, pitch, seven of the left arm, seven of
// the right arm.
#include <json/json.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace navigation_bridge::arm {

constexpr int kWaist=3, kArm=7, kJoints=kWaist+2*kArm;
constexpr int kElbow=3, kWrist=6;
using Config=std::array<double,kJoints>;

struct Vec3 {
  double x{0},y{0},z{0};
  Vec3 operator+(const Vec3 &o) const {return {x+o.x,y+o.y,z+o.z};}
  Vec3 operator-(const Vec3 &o) const {return {x-o.x,y-o.y,z-o.z};}
  Vec3 operator*(double s) const {return {x*s,y*s,z*s};}
  double dot(const Vec3 &o) const {return x*o.x+y*o.y+z*o.z;}
  double norm() const {return std::sqrt(dot(*this));}
};
struct Mat3 {
  double m[3][3]{{1,0,0},{0,1,0},{0,0,1}};
  Mat3 operator*(const Mat3 &o) const {
    Mat3 out;
    for(int r=0;r<3;++r)for(int c=0;c<3;++c)out.m[r][c]=m[r][0]*o.m[0][c]+m[r][1]*o.m[1][c]+m[r][2]*o.m[2][c];
    return out;
  }
  Vec3 operator*(const Vec3 &v) const {
    return {m[0][0]*v.x+m[0][1]*v.y+m[0][2]*v.z,m[1][0]*v.x+m[1][1]*v.y+m[1][2]*v.z,
            m[2][0]*v.x+m[2][1]*v.y+m[2][2]*v.z};
  }
  // Transpose times vector: a world direction expressed in this frame.
  Vec3 inverse(const Vec3 &v) const {
    return {m[0][0]*v.x+m[1][0]*v.y+m[2][0]*v.z,m[0][1]*v.x+m[1][1]*v.y+m[2][1]*v.z,
            m[0][2]*v.x+m[1][2]*v.y+m[2][2]*v.z};
  }
};
inline Mat3 quatMatrix(double w,double x,double y,double z) {
  const double n=std::sqrt(w*w+x*x+y*y+z*z);w/=n;x/=n;y/=n;z/=n;
  Mat3 out;
  out.m[0][0]=1-2*(y*y+z*z);out.m[0][1]=2*(x*y-w*z);out.m[0][2]=2*(x*z+w*y);
  out.m[1][0]=2*(x*y+w*z);out.m[1][1]=1-2*(x*x+z*z);out.m[1][2]=2*(y*z-w*x);
  out.m[2][0]=2*(x*z-w*y);out.m[2][1]=2*(y*z+w*x);out.m[2][2]=1-2*(x*x+y*y);
  return out;
}
// Rotation by an angle about a unit axis (Rodrigues).
inline Mat3 axisRotation(const Vec3 &a,double angle) {
  const double c=std::cos(angle),s=std::sin(angle),t=1-c;
  Mat3 out;
  out.m[0][0]=c+a.x*a.x*t;out.m[0][1]=a.x*a.y*t-a.z*s;out.m[0][2]=a.x*a.z*t+a.y*s;
  out.m[1][0]=a.y*a.x*t+a.z*s;out.m[1][1]=c+a.y*a.y*t;out.m[1][2]=a.y*a.z*t-a.x*s;
  out.m[2][0]=a.z*a.x*t-a.y*s;out.m[2][1]=a.z*a.y*t+a.x*s;out.m[2][2]=c+a.z*a.z*t;
  return out;
}
inline double pointSegment(const Vec3 &point,const Vec3 &a,const Vec3 &b) {
  const Vec3 ab=b-a;const double length2=ab.dot(ab);
  const double t=length2<=1e-18?0.0:std::min(1.0,std::max(0.0,(point-a).dot(ab)/length2));
  return (point-(a+ab*t)).norm();
}
// Distance to an axis-aligned box; negative depth when inside.
inline double pointBox(const Vec3 &p,const Vec3 &low,const Vec3 &high) {
  const Vec3 outside{std::max(std::max(low.x-p.x,p.x-high.x),0.0),std::max(std::max(low.y-p.y,p.y-high.y),0.0),
                     std::max(std::max(low.z-p.z,p.z-high.z),0.0)};
  const double distance=outside.norm();
  if(distance>0)return distance;
  return -std::min({p.x-low.x,high.x-p.x,p.y-low.y,high.y-p.y,p.z-low.z,high.z-p.z});
}

struct Joint {Vec3 pos;Mat3 fixed;Vec3 axis;std::string name;};
struct Volume {
  enum Shape {Capsule,Sphere,Box};
  std::string name;bool torso_frame{false};Shape shape{Capsule};Vec3 a,b;double radius{0};
};
struct Capsule {Vec3 a,b;double radius{0};};
struct ArmPoints {Vec3 shoulder,elbow,wrist,tool,tip;Mat3 wrist_rotation;};
struct Control {
  struct ReferenceChangeLimits {
    double q_rad{0.01},dq_rad_s{0.05},tau_nm{0.1},kp{1e-4},kd{1e-4};
  };
  double rate_hz{50},kp[kJoints]{},kd[kJoints]{};
  Config torque_limit{};
  ReferenceChangeLimits integration_reference_limits;
  bool integration_measured_collision_check{true};
  bool runtime_threshold_protection_enabled{true};
  double integration_body_leg_velocity_rad_s{0},integration_body_leg_displacement_rad{0};
  double integration_body_roll_pitch_absolute_rad{0},integration_body_roll_pitch_change_rad{0},
         integration_body_gyro_norm_rad_s{0};
  double integration_joint_velocity_violation_s{0};
  int motor_mode{1};
  double engage_s{1},release_s{0.8},fast_release_s{0.2},rate_ramp_s{0.25},lowstate_hold_s{0.1},
         lowstate_release_s{1},status_stale_s{2},tracking_error_rad{0.3},tracking_error_s{0.5},
         arrival_error_rad{0.1},arrival_wait_s{1.0};
};
struct Limits {
  double max_joint_speed{1.0},max_duration_s{60},min_segment_s{0.02},start_tolerance{0.05},max_check_step{0.05};
  int max_points{64};
};

class Model {
public:
  static Model load(const std::string &path,const std::string &end_effector) {
    std::ifstream stream(path);
    if(!stream)throw std::runtime_error("arm model not readable: "+path);
    Json::Value data;Json::CharReaderBuilder builder;std::string errors;
    if(!Json::parseFromStream(builder,stream,&data,&errors))throw std::runtime_error("arm model is not JSON: "+errors);
    return Model(data,end_effector);
  }
  Model(const Json::Value &data,const std::string &end_effector) : end_effector_(end_effector) {
    if(!data["end_effectors"].isMember(end_effector))throw std::runtime_error("unknown end effector: "+end_effector);
    first_motor_=data["first_motor_index"].asInt();weight_motor_=data["weight_motor_index"].asInt();
    const double margin=number(data["limits"]["joint_margin_rad"]);
    int index=0;
    for(const char *name:{"waist","left","right"}) {
      const auto &chain=data["chains"][name];
      const int expected=std::string(name)=="waist"?kWaist:kArm;
      if(!chain.isArray()||static_cast<int>(chain.size())!=expected)throw std::runtime_error("arm model chain size");
      for(const auto &item:chain) {
        Joint joint;joint.name=item["joint"].asString();joint.pos=vector(item["pos"]);joint.axis=vector(item["axis"]);
        const auto &q=item["quat"];
        if(!q.isArray()||q.size()!=4)throw std::runtime_error("arm model quaternion");
        joint.fixed=quatMatrix(number(q[0]),number(q[1]),number(q[2]),number(q[3]));
        if(std::abs(joint.axis.norm()-1.0)>1e-9)throw std::runtime_error("arm model joint axis is not a unit vector");
        if(data["motor_order"][index].asString()!=joint.name)throw std::runtime_error("arm model chains do not follow the motor order");
        const auto &range=item["range"];
        if(!range.isArray()||range.size()!=2)throw std::runtime_error("arm model joint range");
        lower_[index]=number(range[0])+margin;upper_[index]=number(range[1])-margin;
        if(!(lower_[index]<upper_[index]))throw std::runtime_error("arm model joint range is empty");
        joints_[index++]=joint;
      }
    }
    if(data["motor_order"].size()!=static_cast<Json::ArrayIndex>(kJoints))throw std::runtime_error("arm model must list 17 joints");
    const auto &effector=data["end_effectors"][end_effector];
    tool_=vector(effector["tool"]);tip_=vector(effector["tip"]);hand_radius_=positive(effector["radius"]);
    if(effector.isMember("collision_capsules")) {
      const auto &capsules=effector["collision_capsules"];
      if(!capsules.isArray()||capsules.empty()||capsules.size()>64)
        throw std::runtime_error("hand collision capsules must contain 1 to 64 wrist-frame capsules");
      for(const auto &item:capsules) {
        if(!item.isObject()||item.size()!=3)
          throw std::runtime_error("hand collision capsule must contain a_m, b_m, radius_m");
        hand_capsules_.push_back({vector(item["a_m"]),vector(item["b_m"]),positive(item["radius_m"])});
      }
    }
    forearm_radius_=positive(data["arm_capsules"]["forearm_radius"]);
    forearm_start_=number(data["arm_capsules"]["forearm_from_elbow_m"]);
    margin_=number(data["clearance_margin_m"]);spacing_=positive(data["sample_spacing_m"]);
    for(const auto &item:data["keep_out"]) {
      Volume volume;volume.name=item["name"].asString();
      const std::string frame=item["frame"].asString(),shape=item["shape"].asString();
      if(frame!="torso"&&frame!="pelvis")throw std::runtime_error("unknown keep-out frame: "+frame);
      volume.torso_frame=frame=="torso";
      if(shape=="capsule"){volume.shape=Volume::Capsule;volume.a=vector(item["a"]);volume.b=vector(item["b"]);volume.radius=positive(item["radius"]);}
      else if(shape=="sphere"){volume.shape=Volume::Sphere;volume.a=vector(item["c"]);volume.radius=positive(item["radius"]);}
      else if(shape=="box"){volume.shape=Volume::Box;volume.a=vector(item["min"]);volume.b=vector(item["max"]);}
      else throw std::runtime_error("unknown keep-out shape: "+shape);
      volumes_.push_back(volume);
    }
    const auto &limits=data["limits"];
    limits_.max_joint_speed=positive(limits["max_joint_speed_rad_s"]);limits_.max_points=limits["max_points"].asInt();
    limits_.max_duration_s=positive(limits["max_duration_s"]);limits_.min_segment_s=positive(limits["min_segment_s"]);
    limits_.start_tolerance=positive(limits["start_tolerance_rad"]);limits_.max_check_step=positive(limits["max_check_step_rad"]);
    if(limits_.max_points<2)throw std::runtime_error("arm model max_points");
    const auto &control=data["control"];
    const auto required_control=[&](const char *name) {
      if(!control.isMember(name))throw std::runtime_error("arm model requires "+std::string(name));
      return positive(control[name]);
    };
    control_.integration_body_leg_velocity_rad_s=required_control("integration_body_leg_velocity_rad_s");
    control_.integration_body_leg_displacement_rad=required_control("integration_body_leg_displacement_rad");
    control_.integration_body_roll_pitch_absolute_rad=required_control("integration_body_roll_pitch_absolute_rad");
    control_.integration_body_roll_pitch_change_rad=required_control("integration_body_roll_pitch_change_rad");
    control_.integration_body_gyro_norm_rad_s=required_control("integration_body_gyro_norm_rad_s");
    control_.integration_joint_velocity_violation_s=required_control("integration_joint_velocity_violation_s");
    if(control_.integration_joint_velocity_violation_s>0.5)
      throw std::runtime_error("integration joint velocity violation duration must not exceed 0.5 s");
    if(control.isMember("integration_measured_collision_check")) {
      if(!control["integration_measured_collision_check"].isBool())
        throw std::runtime_error("integration measured collision check must be boolean");
      control_.integration_measured_collision_check=control["integration_measured_collision_check"].asBool();
    }
    if(control.isMember("runtime_threshold_protection_enabled")) {
      if(!control["runtime_threshold_protection_enabled"].isBool())
        throw std::runtime_error("runtime threshold protection must be boolean");
      control_.runtime_threshold_protection_enabled=control["runtime_threshold_protection_enabled"].asBool();
    }
    control_.rate_hz=positive(control["rate_hz"]);control_.motor_mode=control["motor_mode"].asInt();
    control_.engage_s=positive(control["engage_s"]);control_.release_s=positive(control["release_s"]);
    control_.fast_release_s=positive(control["fast_release_s"]);control_.rate_ramp_s=positive(control["rate_ramp_s"]);
    control_.lowstate_hold_s=positive(control["lowstate_hold_s"]);control_.lowstate_release_s=positive(control["lowstate_release_s"]);
    control_.status_stale_s=positive(control["status_stale_s"]);
    control_.tracking_error_rad=positive(control["tracking_error_rad"]);control_.tracking_error_s=positive(control["tracking_error_s"]);
    control_.arrival_error_rad=positive(control["arrival_error_rad"]);control_.arrival_wait_s=positive(control["arrival_wait_s"]);
    if(control.isMember("integration_reference_change_limits")) {
      const auto &change=control["integration_reference_change_limits"];
      if(!change.isObject()||change.size()!=5)
        throw std::runtime_error("integration reference change limits must contain exactly q_rad, dq_rad_s, tau_nm, kp, kd");
      auto &values=control_.integration_reference_limits;
      values.q_rad=positive(change["q_rad"]);values.dq_rad_s=positive(change["dq_rad_s"]);
      values.tau_nm=positive(change["tau_nm"]);values.kp=positive(change["kp"]);values.kd=positive(change["kd"]);
    }
    std::vector<std::string> wrists;
    for(const auto &item:control["wrist_joints"])wrists.push_back(item.asString());
    const auto &torques=control["torque_limit_nm"];
    if(!torques.isNull()&&(!torques.isArray()||torques.size()!=kJoints))
      throw std::runtime_error("arm model torque limits must list 17 joints");
    for(int i=0;i<kJoints;++i) {
      const bool wrist=std::find(wrists.begin(),wrists.end(),joints_[i].name)!=wrists.end();
      const char *group=i<kWaist?"waist":(wrist?"wrist":"arm");
      control_.kp[i]=positive(control["kp"][group]);control_.kd[i]=positive(control["kd"][group]);
      // Old model files retain their original conservative operating bounds.
      control_.torque_limit[i]=torques.isNull()?(i>=kWaist&&(i-kWaist)%kArm>=4?3.0:5.0):positive(torques[i]);
    }
  }

  // Rotation and origin of the torso frame in the pelvis frame.
  void torso(const Config &q,Mat3 &rotation,Vec3 &origin) const {
    rotation=Mat3();origin=Vec3();
    for(int i=0;i<kWaist;++i) {
      origin=origin+rotation*joints_[i].pos;
      rotation=rotation*joints_[i].fixed*axisRotation(joints_[i].axis,q[i]);
    }
  }
  // side 0 = left, 1 = right.
  ArmPoints arm(const Config &q,int side) const {
    Mat3 rotation;Vec3 origin;torso(q,rotation,origin);
    ArmPoints out;
    const int first=kWaist+side*kArm;
    for(int i=0;i<kArm;++i) {
      const Joint &joint=joints_[first+i];
      origin=origin+rotation*joint.pos;
      rotation=rotation*joint.fixed;
      if(i==0)out.shoulder=origin;
      if(i==kElbow)out.elbow=origin;
      if(i==kWrist)out.wrist=origin;
      rotation=rotation*axisRotation(joint.axis,q[first+i]);
    }
    out.tool=origin+rotation*tool_;out.tip=origin+rotation*tip_;out.wrist_rotation=rotation;
    return out;
  }
  // The forearm past the elbow and wrist-local hand link envelopes. Older
  // profiles retain the single wrist-to-tip capsule.
  std::vector<Capsule> capsules(const Config &q,int side) const {
    const ArmPoints points=arm(q,side);
    const Vec3 along=points.wrist-points.elbow;const double length=along.norm();
    const Vec3 start=points.elbow+along*(length>1e-9?std::min(forearm_start_,length)/length:0.0);
    std::vector<Capsule> out{{start,points.wrist,forearm_radius_}};
    if(hand_capsules_.empty())out.push_back({points.wrist,points.tip,hand_radius_});
    else for(const auto &item:hand_capsules_)
      out.push_back({points.wrist+points.wrist_rotation*item.a,
                     points.wrist+points.wrist_rotation*item.b,item.radius});
    return out;
  }
  // Smallest gap between both forearms and hands and each volume; negative is
  // how far inside, margin included. The last entry, "other_arm", is the gap
  // between the two arms.
  std::vector<std::pair<std::string,double>> clearances(const Config &q,int selected_side=-1) const {
    if(selected_side < -1 || selected_side > 1)throw std::invalid_argument("invalid clearance arm");
    Mat3 torso_rotation;Vec3 torso_origin;torso(q,torso_rotation,torso_origin);
    std::array<std::vector<Capsule>,2> capsule{capsules(q,0),capsules(q,1)};
    std::array<std::vector<std::pair<Vec3,double>>,2> samples;
    for(int side=0;side<2;++side)for(const auto &item:capsule[side]) {
      const int count=std::max(1,static_cast<int>(std::ceil((item.b-item.a).norm()/spacing_-1e-9)));
      for(int i=0;i<=count;++i)samples[side].push_back({item.a+(item.b-item.a)*(static_cast<double>(i)/count),item.radius});
    }
    std::vector<std::pair<std::string,double>> out;
    for(const auto &volume:volumes_) {
      double best=std::numeric_limits<double>::infinity();
      for(int side=0;side<2;++side)for(const auto &sample:samples[side]) {
        if(selected_side>=0&&side!=selected_side)continue;
        const Vec3 local=volume.torso_frame?torso_rotation.inverse(sample.first-torso_origin):sample.first;
        double gap=0;
        if(volume.shape==Volume::Capsule)gap=pointSegment(local,volume.a,volume.b)-volume.radius;
        else if(volume.shape==Volume::Sphere)gap=(local-volume.a).norm()-volume.radius;
        else gap=pointBox(local,volume.a,volume.b);
        best=std::min(best,gap-sample.second-margin_);
      }
      out.push_back({volume.name,best});
    }
    double best=std::numeric_limits<double>::infinity();
    for(int side=0;side<2;++side)for(const auto &sample:samples[side])for(const auto &other:capsule[1-side]) {
      best=std::min(best,pointSegment(sample.first,other.a,other.b)-sample.second-other.radius-margin_);
    }
    out.push_back({"other_arm",best});
    return out;
  }
  bool withinLimits(const Config &q,double tolerance=1e-9) const {
    for(int i=0;i<kJoints;++i)if(!(q[i]>=lower_[i]-tolerance&&q[i]<=upper_[i]+tolerance))return false;
    return true;
  }
  double lower(int index) const {return lower_[index];}
  double upper(int index) const {return upper_[index];}
  const Control &control() const {return control_;}
  const Limits &limits() const {return limits_;}
  const std::string &endEffector() const {return end_effector_;}
  const std::string &jointName(int index) const {return joints_[index].name;}
  int firstMotor() const {return first_motor_;}
  int weightMotor() const {return weight_motor_;}

private:
  static double number(const Json::Value &value) {
    if(!value.isNumeric()||!std::isfinite(value.asDouble()))throw std::runtime_error("arm model number");
    return value.asDouble();
  }
  static double positive(const Json::Value &value) {
    const double out=number(value);
    if(!(out>0))throw std::runtime_error("arm model value must be positive");
    return out;
  }
  static Vec3 vector(const Json::Value &value) {
    if(!value.isArray()||value.size()!=3)throw std::runtime_error("arm model vector");
    return {number(value[0]),number(value[1]),number(value[2])};
  }
  std::string end_effector_;
  std::array<Joint,kJoints> joints_;
  std::array<double,kJoints> lower_{},upper_{};
  Vec3 tool_,tip_;
  double hand_radius_{0},forearm_radius_{0},forearm_start_{0},margin_{0},spacing_{0.02};
  std::vector<Volume> volumes_;
  std::vector<Capsule> hand_capsules_;
  Control control_;Limits limits_;
  int first_motor_{12},weight_motor_{29};
};

// Decide, configuration by configuration, whether a path stays clear of the
// body. The first configuration is where the arms already are: an arm that
// starts inside a volume may leave it, never go deeper; once out it stays out.
class PathClearance {
public:
  static constexpr double kTolerance=1e-3;
  explicit PathClearance(const std::vector<std::pair<std::string,double>> &start) {
    for(const auto &item:start){best_[item.first]=item.second;escaped_[item.first]=item.second>=0.0;}
  }
  // Name of the volume this configuration enters, or empty when acceptable.
  std::string step(const std::vector<std::pair<std::string,double>> &clearances) {
    std::string blocking;double worst=0;
    for(const auto &item:clearances) {
      if(item.second>=0.0)escaped_[item.first]=true;
      else if(escaped_[item.first]||item.second<best_[item.first]-kTolerance) {
        if(blocking.empty()||item.second<worst){blocking=item.first;worst=item.second;}
      } else best_[item.first]=std::max(best_[item.first],item.second);
    }
    return blocking;
  }
private:
  std::map<std::string,double> best_;std::map<std::string,bool> escaped_;
};

}  // namespace navigation_bridge::arm
