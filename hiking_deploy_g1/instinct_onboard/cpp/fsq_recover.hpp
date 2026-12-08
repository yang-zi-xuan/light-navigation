#pragma once
#include "control.hpp"

inline cv::Matx33d fsqRotation(const Quat& q) {
    double w=q[0],x=q[1],y=q[2],z=q[3];
    return {1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),
            2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),
            2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)};
}
inline cv::Matx33d fsqYaw(const Quat& q) {
    double w=q[0],x=q[1],y=q[2],z=q[3];
    double yaw=std::atan2(2*(w*z+x*y),1-2*(y*y+z*z)),c=std::cos(yaw),s=std::sin(yaw);
    return {c,-s,0,s,c,0,0,0,1};
}

class FSQRecover {
    struct Frame { std::array<float,63> data; };
    std::vector<Frame> motion_;
    std::array<int,29> node_{};
    Joints signs_{},defaults_{},scale_{},kp_{},kd_{},torque_limit_{};
    std::array<History,5> history_{{History(10,3),History(10,3),History(10,29),History(10,29),History(10,29)}};
    cv::Matx33d alignment_=cv::Matx33d::eye();
    std::unique_ptr<Engine> engine_;
    std::string obs_name_,reference_name_;
    int limit_=0;
    Target held_;
    Quat anchor(size_t index) const {
        const auto& f=motion_[index].data;
        return {f[59],f[60],f[61],f[62]};
    }
public:
    int step=0;
    std::array<float,930> obs{};
    std::array<float,650> reference{};
    Joints action{};
    FSQRecover(const fs::path& path,const Robot& robot,double frequency):torque_limit_(robot.torque) {
        auto c=YAML::LoadFile((path/"deploy.yaml").string());
        require(c["schema_version"].as<int>()==1,"Unsupported FSQ bundle");
        require(std::abs(frequency-50)<1e-6 && std::abs(c["fps"].as<double>()-50)<1e-6,"FSQ requires 50 Hz control and motion");
        int frames=c["frames"].as<int>();
        limit_=std::min(frames,c["max_steps"].as<int>());
        require(frames>=3&&limit_>=3,"FSQ motion must have at least 3 steps");
        motion_.resize(frames);
        std::ifstream file(path/c["motion"].as<std::string>(),std::ios::binary);
        require(bool(file),"Cannot open FSQ motion");
        file.read(reinterpret_cast<char*>(motion_.data()),frames*63*sizeof(float));
        require(file.gcount()==std::streamsize(frames*63*sizeof(float))&&file.peek()==EOF,"Invalid FSQ motion size");
        for(const auto& f:motion_)for(float x:f.data)require(std::isfinite(x),"Non-finite FSQ motion");
        defaults_=floats<29>(c["default_joint_pos"]);scale_=floats<29>(c["action_scale"]);
        kp_=floats<29>(c["joint_stiffness"]);kd_=floats<29>(c["joint_damping"]);
        auto motors=c["mj2lab"].as<std::vector<int>>();auto names=c["joint_names"].as<std::vector<std::string>>();
        require(motors.size()==29&&names.size()==29,"Invalid FSQ joint mapping");
        std::array<bool,29> seen{};
        for(int i=0;i<29;++i) {
            int motor=motors[i];require(motor>=0&&motor<29&&!seen[motor],"Invalid FSQ motor permutation");seen[motor]=true;
            auto it=std::find(robot.motor.begin(),robot.motor.end(),motor);
            require(it!=robot.motor.end(),"FSQ motor missing from robot");int n=int(it-robot.motor.begin());
            require(robot.names[n]==names[i],"FSQ joint name and motor disagree: "+names[i]);
            node_[i]=n;signs_[i]=robot.sign[n];
            require(std::isfinite(defaults_[i])&&std::isfinite(scale_[i])&&scale_[i]>0&&
                    std::isfinite(kp_[i])&&kp_[i]>=0&&kp_[i]<=500&&std::isfinite(kd_[i])&&kd_[i]>=0&&kd_[i]<=20,"Invalid FSQ gains/scales");
        }
        auto inputs=c["input_names"].as<std::vector<std::string>>();require(inputs.size()==2,"FSQ needs two inputs");
        obs_name_=inputs[0];reference_name_=inputs[1];
        engine_=std::make_unique<Engine>((path/c["engine"].as<std::string>()).string());
        require(engine_->bindings.size()==3&&engine_->input(obs_name_).size==930&&
                engine_->input(reference_name_).size==650&&engine_->output().size==29,"Invalid FSQ engine dimensions");
        reset(Target{});
    }
    void reset(const Target& previous) {
        step=0;action.fill(0);obs.fill(0);reference.fill(0);alignment_=cv::Matx33d::eye();held_=previous;
        held_.torque_limit=torque_limit_;
        for(auto& h:history_) {std::fill(h.data.begin(),h.data.end(),0.f);h.head=0;h.filled=true;}
    }
    const Engine& engine() const {return *engine_;}
    bool finished() const {return step>=limit_;}
    Target run(const State& state) {
        for(float x:state.pelvis)require(std::isfinite(x),"Invalid FSQ pelvis quaternion");
        for(float x:state.pelvis_gyro)require(std::isfinite(x),"Invalid FSQ pelvis gyroscope");
        if(step<2) {
            alignment_=fsqYaw(state.pelvis)*fsqYaw(anchor(0)).t();
            ++step;return held_;
        }
        // Match unitree_cpp_env's unscaled pelvis observations, in motor coordinates.
        double w=state.pelvis[0],x=state.pelvis[1],y=state.pelvis[2],z=state.pelvis[3];
        Vec3 g{float(2*(-z*x+w*y)),float(-2*(z*y+w*x)),float(1-2*(w*w+z*z))};
        Joints q{},dq{};
        for(int i=0;i<29;++i) {q[i]=state.q[node_[i]]*signs_[i]-defaults_[i];dq[i]=state.dq[node_[i]]*signs_[i];}
        const float* values[]={g.data(),state.pelvis_gyro.data(),q.data(),dq.data(),action.data()};
        size_t offset=0;
        for(size_t i=0;i<history_.size();++i) {auto& h=history_[i];h.push(values[i]);h.flatten(obs.data()+offset);offset+=h.data.size();}
        for(int k=0;k<10;++k) {
            size_t index=std::min(size_t(step+k),size_t(limit_-1));const auto& f=motion_[index].data;
            std::copy_n(f.data(),29,reference.data()+k*29);
            std::copy_n(f.data()+29,29,reference.data()+290+k*29);
            reference[580+k]=f[58];
            auto rot=fsqRotation(state.pelvis).t()*alignment_*fsqRotation(anchor(index));
            for(int row=0;row<3;++row)for(int col=0;col<2;++col)reference[590+k*6+row*2+col]=float(rot(row,col));
        }
        std::copy(obs.begin(),obs.end(),engine_->input(obs_name_).data);
        std::copy(reference.begin(),reference.end(),engine_->input(reference_name_).data);
        engine_->run();std::copy_n(engine_->output().data,29,action.begin());
        Target t;
        t.torque_limit=torque_limit_;
        for(int i=0;i<29;++i) {
            require(std::isfinite(action[i]),"Non-finite FSQ action");int n=node_[i];
            t.q[n]=(action[i]*scale_[i]+defaults_[i])*signs_[i];t.kp[n]=kp_[i];t.kd[n]=kd_[i];
        }
        held_=t;if(step<limit_)++step;return t;
    }
};
