#include "fsq_recover.hpp"

// Offline only: no DDS, joystick subscription, camera or command publisher.
int main(int argc,char** argv) {
    try {
        require(argc==5,"Usage: replay_fsq ROBOT_DEPLOY FSQ_BUNDLE FIXTURE OUTPUT");
        auto cfg=YAML::Load("class_name: G1_29Dof_TorsoBaseRev1\njoint_pos_protect_ratio: 2.0\ncomputer_clip_torque: false\n");
        Robot robot(cfg,YAML::LoadFile(argv[1]));FSQRecover policy(argv[2],robot,50);
        auto fixture=YAML::LoadFile(argv[3]);std::ofstream output(argv[4],std::ios::binary);
        require(bool(output),"Cannot open replay output");
        auto write=[&](const auto& values){output.write(reinterpret_cast<const char*>(values.data()),values.size()*sizeof(float));};
        for(auto row:fixture) {
            State s;s.q=floats<29>(row["q"]);s.dq=floats<29>(row["dq"]);s.pelvis=floats<4>(row["quat"]);s.pelvis_gyro=floats<3>(row["gyro"]);
            if(row["reset"]) {
                Target held;held.q=floats<29>(row["reset"]["q"]);held.kp=floats<29>(row["reset"]["kp"]);held.kd=floats<29>(row["reset"]["kd"]);
                policy.reset(held);
            }
            if(row["previous_action"])policy.action=floats<29>(row["previous_action"]);
            double began=monotime();auto target=policy.run(s);float ms=float((monotime()-began)*1000);
            auto motor=robot.motorTarget(s,target);
            write(policy.obs);write(policy.reference);write(policy.action);
            write(motor.q);write(motor.kp);write(motor.kd);write(motor.dq);write(motor.tau);
            write(std::array<float,3>{float(policy.step),float(policy.finished()),ms});
        }
        require(bool(output),"Replay output write failed");
        std::cout<<"FSQ offline replay: "<<fixture.size()<<" steps\n";
        return 0;
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
