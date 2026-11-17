#include "navigation_bridge/arm_kinematics.hpp"
#include <iostream>

using namespace navigation_bridge::arm;
namespace {
int checks=0;
void check(bool value,const std::string &description){++checks;if(!value)throw std::runtime_error(description);}
bool near(double a,double b,double tolerance=1e-9){return std::abs(a-b)<=tolerance;}
bool near(const Vec3 &a,const Json::Value &b,double tolerance=1e-9) {
  return near(a.x,b[0].asDouble(),tolerance)&&near(a.y,b[1].asDouble(),tolerance)&&near(a.z,b[2].asDouble(),tolerance);
}
Json::Value read(const std::string &path) {
  std::ifstream stream(path);Json::Value value;Json::CharReaderBuilder builder;std::string errors;
  if(!stream||!Json::parseFromStream(builder,stream,&value,&errors))throw std::runtime_error("unreadable: "+path);
  return value;
}
}

int main(int argc,char **argv) {
  if(argc!=3){std::cerr<<"usage: test_arm_kinematics MODEL.json CASES.json\n";return 2;}
  const std::string model_path=argv[1];
  const Json::Value fixture=read(argv[2]);
  std::map<std::string,Model> models{{"rubber_hand",Model::load(model_path,"rubber_hand")},
                                 {"dex3",Model::load(model_path,"dex3")},
                                 {"inspire_dfq",Model::load(model_path,"inspire_dfq")}};
  check(fixture["cases"].size()>=20,"the shared fixture has cases");
  for(const auto &item:fixture["cases"]) {
    const Model &model=models.at(item["end_effector"].asString());
    Config q{};
    for(int i=0;i<kJoints;++i)q[i]=item["q"][i].asDouble();
    const char *sides[2]={"left","right"};
    for(int side=0;side<2;++side) {
      const ArmPoints points=model.arm(q,side);
      const auto &expected=item[sides[side]];
      check(near(points.shoulder,expected["shoulder"])&&near(points.elbow,expected["elbow"])&&
            near(points.wrist,expected["wrist"])&&near(points.tool,expected["tool"])&&near(points.tip,expected["tip"]),
            "arm points match the Python implementation");
    }
    const auto clearances=model.clearances(q);
    check(clearances.size()==item["clearances"].size(),"the same volumes are checked");
    for(const auto &entry:clearances)
      check(item["clearances"].isMember(entry.first)&&near(entry.second,item["clearances"][entry.first].asDouble(),1e-9),
            "clearance of "+entry.first+" matches the Python implementation");
  }

  const Model &model=models.at("rubber_hand");
  check(!model.control().runtime_threshold_protection_enabled,
        "runtime threshold stops are disabled by the active arm model");
  auto threshold_old_data=read(model_path);threshold_old_data["control"].removeMember("runtime_threshold_protection_enabled");
  check(Model(threshold_old_data,"rubber_hand").control().runtime_threshold_protection_enabled,
        "older arm models keep runtime threshold protection enabled");
  for(const auto &bad:std::vector<Json::Value>{Json::nullValue,0,1,"false"}) {
    auto bad_data=read(model_path);bad_data["control"]["runtime_threshold_protection_enabled"]=bad;
    bool rejected=false;
    try {const Model invalid(bad_data,"rubber_hand");}catch(const std::runtime_error &){rejected=true;}
    check(rejected,"non-boolean runtime threshold protection setting is refused");
  }
  check(model.firstMotor()==12&&model.weightMotor()==29,"motor indices of the arm interface");
  check(model.jointName(0)=="waist_yaw"&&model.jointName(3)=="left_shoulder_pitch"&&model.jointName(16)=="right_wrist_yaw",
        "joints follow the motor order");
  check(near(model.control().kp[0],60)&&near(model.control().kp[3],60)&&near(model.control().kp[8],40)&&
        near(model.control().kp[7],60)&&near(model.control().kd[16],1.5),"gains: wrist pitch and yaw are softer");
  const auto &reference_limits=model.control().integration_reference_limits;
  check(near(model.control().integration_body_leg_velocity_rad_s,.75)&&
        near(model.control().integration_body_leg_displacement_rad,.40),
        "Integration uses the configured fivefold leg feedback limits");
  check(near(model.control().integration_body_roll_pitch_absolute_rad,.60)&&
        near(model.control().integration_body_roll_pitch_change_rad,.25)&&
        near(model.control().integration_body_gyro_norm_rad_s,1.05),
        "Integration uses the configured body feedback limits");
  for(const char *field:{"integration_body_leg_velocity_rad_s","integration_body_leg_displacement_rad",
                        "integration_body_roll_pitch_absolute_rad","integration_body_roll_pitch_change_rad",
                        "integration_body_gyro_norm_rad_s","integration_joint_velocity_violation_s"}) {
    auto missing_data=read(model_path);missing_data["control"].removeMember(field);
    bool missing_rejected=false;
    try {const Model invalid(missing_data,"rubber_hand");}catch(const std::runtime_error &){missing_rejected=true;}
    check(missing_rejected,"leg feedback limits must be explicitly configured");
    for(int fault=0;fault<9;++fault) {
      auto bad_data=read(model_path);auto &value=bad_data["control"][field];
      if(fault==0)value=Json::nullValue;
      if(fault==1)value=0;
      if(fault==2)value=-.1;
      if(fault==3)value=true;
      if(fault==4)value="0.75";
      if(fault==5)value=Json::arrayValue;
      if(fault==6)value=Json::objectValue;
      if(fault==7)value=std::numeric_limits<double>::infinity();
      if(fault==8)value=std::numeric_limits<double>::quiet_NaN();
      bool rejected=false;
      try {const Model invalid(bad_data,"rubber_hand");}catch(const std::runtime_error &){rejected=true;}
      check(rejected,"invalid configured leg feedback limits are refused");
    }
  }
  check(near(model.control().integration_joint_velocity_violation_s,.50),
        "Integration velocity violation duration is explicitly configured");
  auto long_velocity_data=read(model_path);
  long_velocity_data["control"]["integration_joint_velocity_violation_s"]=.50001;
  bool long_velocity_rejected=false;
  try {const Model invalid(long_velocity_data,"rubber_hand");}catch(const std::runtime_error &){long_velocity_rejected=true;}
  check(long_velocity_rejected,"velocity confirmation beyond 0.5 seconds is refused");
  check(near(reference_limits.q_rad,.35)&&near(reference_limits.dq_rad_s,1)&&near(reference_limits.tau_nm,10)&&
        near(reference_limits.kp,20)&&near(reference_limits.kd,2),"Integration reads each configured reference-change limit");
  auto reference_old_data=read(model_path);reference_old_data["control"].removeMember("integration_reference_change_limits");
  const Model reference_old_model(reference_old_data,"rubber_hand");
  const auto &old_reference_limits=reference_old_model.control().integration_reference_limits;
  check(near(old_reference_limits.q_rad,.01)&&near(old_reference_limits.dq_rad_s,.05)&&
        near(old_reference_limits.tau_nm,.1)&&near(old_reference_limits.kp,1e-4)&&near(old_reference_limits.kd,1e-4),
        "old model files retain all five original reference-change limits");
  for(int fault=0;fault<9;++fault) {
    auto bad_data=read(model_path);auto &bad=bad_data["control"]["integration_reference_change_limits"];
    if(fault==0)bad=Json::nullValue;
    if(fault==1)bad["q_rad"]=0;
    if(fault==2)bad["q_rad"]=-.35;
    if(fault==3)bad["q_rad"]=true;
    if(fault==4)bad["q_rad"]="0.35";
    if(fault==5)bad.removeMember("q_rad");
    if(fault==6)bad["extra"]=1;
    if(fault==7)bad["q_rad"]=std::numeric_limits<double>::infinity();
    if(fault==8)bad["q_rad"]=std::numeric_limits<double>::quiet_NaN();
    bool rejected=false;
    try {const Model invalid(bad_data,"rubber_hand");}catch(const std::runtime_error &){rejected=true;}
    check(rejected,"malformed reference-change limits are refused");
  }
  check(near(model.control().torque_limit[0],88)&&near(model.control().torque_limit[1],35)&&
        near(model.control().torque_limit[3],25)&&near(model.control().torque_limit[7],25)&&
        near(model.control().torque_limit[8],5)&&near(model.control().torque_limit[16],5),
        "per-joint effort bounds follow the official model, including wrist roll");
  Json::Value old_data=read(model_path);old_data["control"].removeMember("torque_limit_nm");
  const Model old_model(old_data,"rubber_hand");
  check(near(old_model.control().torque_limit[3],5)&&near(old_model.control().torque_limit[7],3),
        "old model files keep their conservative torque bounds");
  const Model dfq=Model::load(model_path,"inspire_dfq");
  check(!dfq.control().integration_measured_collision_check,"official Integration uses planned collision checks");
  auto collision_old_data=read(model_path);collision_old_data["control"].removeMember("integration_measured_collision_check");
  check(Model(collision_old_data,"inspire_dfq").control().integration_measured_collision_check,
        "older model files retain the measured collision check");
  for(const auto &bad:std::vector<Json::Value>{Json::nullValue,1,"false"}) {
    auto bad_data=read(model_path);bad_data["control"]["integration_measured_collision_check"]=bad;
    bool rejected=false;
    try {const Model invalid(bad_data,"inspire_dfq");}catch(const std::runtime_error &){rejected=true;}
    check(rejected,"non-boolean collision policy is refused");
  }
  for(int fault=0;fault<11;++fault) {
    auto bad_data=read(model_path);auto &bad=bad_data["end_effectors"]["inspire_dfq"]["collision_capsules"];
    if(fault==0)bad=Json::nullValue;
    if(fault==1)bad=Json::arrayValue;
    if(fault==2)bad.resize(65);
    if(fault==3)bad[0]["radius_m"]=0;
    if(fault==4)bad[0]["radius_m"]=-.1;
    if(fault==5)bad[0]["radius_m"]=true;
    if(fault==6)bad[0]["a_m"][0]=std::numeric_limits<double>::quiet_NaN();
    if(fault==7)bad[0]["b_m"][0]=std::numeric_limits<double>::infinity();
    if(fault==8)bad[0]["a_m"].resize(2);
    if(fault==9)bad[0].removeMember("radius_m");
    if(fault==10)bad[0]["extra"]=1;
    bool rejected=false;
    try {const Model invalid(bad_data,"inspire_dfq");}catch(const std::runtime_error &){rejected=true;}
    check(rejected,"malformed hand collision capsules are refused");
  }
  const Config observed{.012388,-.035987,-.088245,.258224,.195834,-.015436,1.203312,
                        -.044989,.002888,.100703,.231547,-.168954,.021991,1.253119,.09404,.015783,-.119686};
  const std::string fixture_path=argv[2];
  const auto bounds=read(fixture_path.substr(0,fixture_path.find_last_of('/')+1)+"inspire_dfq_collision_bounds.json");
  check(bounds["bounds"].size()==26,"coverage fixture contains all official hand collision links");
  for(int side=0;side<2;++side) {
    const auto points=dfq.arm(observed,side);const auto capsules=dfq.capsules(observed,side);
    check(capsules.size()==14,"one forearm and all thirteen hand capsules are checked");
    for(const auto &link:bounds["bounds"])for(const char *key:{"continuous_wrist_aabb_m",
        "fine_sampled_wrist_aabb_m","fine_continuous_wrist_aabb_m"}) {
      const auto &box=link[key];const auto &capsule=capsules.at(link["capsule_index"].asInt()+1);
      for(int corner=0;corner<8;++corner) {
        const Vec3 local{box[corner&1?1:0][0].asDouble(),box[corner&2?1:0][1].asDouble(),
                         box[corner&4?1:0][2].asDouble()};
        const Vec3 world=points.wrist+points.wrist_rotation*local;
        check(pointSegment(world,capsule.a,capsule.b)<=capsule.radius+1e-10,
              "local hand capsules cover every official swept link AABB corner after wrist transformation");
      }
    }
  }
  const auto left=dfq.clearances(observed,0),right=dfq.clearances(observed,1),combined=dfq.clearances(observed);
  for(std::size_t i=0;i<combined.size();++i)
    check(near(combined[i].second,std::min(left[i].second,right[i].second)),
          "a per-arm clearance retains each arm before taking the combined minimum");
  for(int fault=0;fault<3;++fault) {
    auto bad_data=read(model_path);
    if(fault==0)bad_data["control"]["torque_limit_nm"].resize(16);
    if(fault==1)bad_data["control"]["torque_limit_nm"][3]=0;
    if(fault==2)bad_data["control"]["torque_limit_nm"][3]="25";
    bool rejected=false;
    try {const Model invalid(bad_data,"rubber_hand");}catch(const std::runtime_error &){rejected=true;}
    check(rejected,"invalid per-joint torque bounds are refused");
  }
  Config zero{};
  check(model.withinLimits(zero),"the zero pose is inside the limits");
  Config beyond=zero;beyond[6]=2.08;  // the elbow limit is 2.0944 minus the margin
  check(!model.withinLimits(beyond),"the joint margin is applied");

  // An arm that starts inside a volume may leave it and must then stay out.
  const std::vector<std::pair<std::string,double>> inside{{"torso",0.05},{"lower_body",-0.02}};
  PathClearance path(inside);
  check(path.step({{"torso",0.05},{"lower_body",-0.01}}).empty(),"moving outward from inside is allowed");
  check(path.step({{"torso",0.05},{"lower_body",-0.03}})=="lower_body","going deeper than the start is refused");
  check(path.step({{"torso",0.05},{"lower_body",0.01}}).empty(),"leaving the volume is allowed");
  check(path.step({{"torso",0.05},{"lower_body",-0.001}})=="lower_body","re-entering after leaving is refused");
  check(path.step({{"torso",-0.01},{"lower_body",0.02}})=="torso","entering a volume that was clear is refused");
  PathClearance both({{"torso",0.1},{"head",0.1}});
  check(both.step({{"torso",-0.01},{"head",-0.05}})=="head","the deepest entered volume is named");

  bool refused=false;
  try {Model::load(model_path,"gripper");} catch(const std::runtime_error &) {refused=true;}
  check(refused,"an unknown end effector is refused");
  std::cout<<"arm_kinematics checks="<<checks<<"\n";
}
