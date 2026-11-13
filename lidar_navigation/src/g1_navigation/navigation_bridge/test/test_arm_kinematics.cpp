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
  std::map<std::string,Model> models{{"rubber_hand",Model::load(model_path,"rubber_hand")},{"dex3",Model::load(model_path,"dex3")}};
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
  check(model.firstMotor()==12&&model.weightMotor()==29,"motor indices of the arm interface");
  check(model.jointName(0)=="waist_yaw"&&model.jointName(3)=="left_shoulder_pitch"&&model.jointName(16)=="right_wrist_yaw",
        "joints follow the motor order");
  check(near(model.control().kp[0],60)&&near(model.control().kp[3],60)&&near(model.control().kp[8],40)&&
        near(model.control().kp[7],60)&&near(model.control().kd[16],1.5),"gains: wrist pitch and yaw are softer");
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
