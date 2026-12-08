#pragma once
#include "default_pose_return.hpp"
#include "engine.hpp"
#include "crouch.hpp"
#include <yaml-cpp/yaml.h>
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <regex>

using Joints = std::array<float, 29>;
using Vec3 = std::array<float, 3>;
using Quat = std::array<float, 4>;
namespace fs = std::filesystem;
inline double monotime() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
inline double walltime() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }
template<class T> T value(const YAML::Node& n, const char* key, T fallback) {
    return n && n[key] && !n[key].IsNull() ? n[key].as<T>() : fallback;
}
template<size_t N> std::array<float, N> floats(const YAML::Node& n) {
    require(n.IsSequence() && n.size() == N, "Invalid vector dimension");
    std::array<float, N> r{};
    for (size_t i = 0; i < N; ++i) r[i] = n[i].as<float>();
    return r;
}
inline Vec3 gravity(const Quat& q) {
    double w=q[0], x=q[1], y=q[2], z=q[3], n=w*w+x*x+y*y+z*z;
    require(std::isfinite(n) && n > 0, "Invalid IMU quaternion");
    return {float(2*(w*y-x*z)/n), float(-2*(w*x+y*z)/n), float(-1+2*(x*x+y*y)/n)};
}
inline YAML::Node resolvePolicyConfig(YAML::Node config) {
    auto policy=config["policies"]["d435_student"];
    if(policy["variant"]) {
        auto selected=policy["variants"][policy["variant"].as<std::string>()];
        require(selected.IsMap(),"Unknown D435 variant");
        for(auto kv:selected) {
            auto key=kv.first.as<std::string>();
            if(key=="depth")for(auto d:kv.second)policy[key][d.first.as<std::string>()]=d.second;
            else policy[key]=kv.second;
        }
        config["camera"]["stream_fps"]=selected["stream_fps"];
    }
    return config;
}
inline bool buttonHeld(uint16_t keys,const std::vector<std::pair<int,int>>& buttons) {
    for(auto kv:buttons)if((keys&kv.first)==kv.first)return true;
    return false;
}
inline int policyRequest(uint16_t keys,uint16_t previous,const std::vector<std::pair<int,int>>& buttons,bool blocked=false) {
    if(!blocked)for(auto kv:buttons)
        if((keys&kv.first)==kv.first&&(previous&kv.first)!=kv.first)return kv.second;
    return -1;
}
struct State {
    Joints q{}, dq{}, tau_est{};
    Quat pelvis{1,0,0,0}, torso{1,0,0,0};
    Vec3 pelvis_gyro{}, torso_gyro{};
    double received=0, torso_received=0, joy_received=0, vln_received=0;
    float lx=0, ly=0, rx=0, vln_lx=0, vln_ly=0, vln_rx=0;
    uint16_t keys=0;
    uint8_t mode_machine=0;
};
struct Target { Joints q{}, dq{}, tau{}, kp{}, kd{}, torque_limit{}; };
inline Target blend(const Target& a, const Target& b, float w) {
    Target r;
    auto f=[w](const Joints& x, const Joints& y, Joints& z) {
        for (size_t i=0;i<29;++i) z[i]=(1-w)*x[i]+w*y[i];
    };
    f(a.q,b.q,r.q); f(a.dq,b.dq,r.dq); f(a.tau,b.tau,r.tau); f(a.kp,b.kp,r.kp); f(a.kd,b.kd,r.kd);
    f(a.torque_limit,b.torque_limit,r.torque_limit);
    return r;
}
struct Robot {
    std::array<int,29> motor{};
    Joints sign{}, low{}, high{}, torque{}, position_low{}, position_high{};
    std::vector<std::string> names;
    bool clip;
    Robot(const YAML::Node& cfg, const YAML::Node& deploy) {
        require(cfg["class_name"].as<std::string>() == "G1_29Dof_TorsoBaseRev1", "C++ entry requires G1_29Dof_TorsoBaseRev1");
        auto j=deploy["joints"];
        names=j["node_order"].as<std::vector<std::string>>();
        require(names.size()==29, "Expected 29 joints");
        sign=floats<29>(j["node_to_motor_sign"]);
        low=floats<29>(j["hardware_limits_low_node_order"]);
        high=floats<29>(j["hardware_limits_high_node_order"]);
        position_low=low; position_high=high;
        torque=floats<29>(j["hardware_torque_limits_node_order"]);
        float ratio=cfg["joint_pos_protect_ratio"].as<float>();
        for(size_t i=0;i<29;++i) {
            motor[i]=j["node_to_motor"][i].as<int>();
            float mid=(low[i]+high[i])/2, half=(high[i]-low[i])/2;
            low[i]=mid-half*ratio; high[i]=mid+half*ratio;
        }
        clip=value(cfg,"computer_clip_torque",true);
    }
    int nodeIndex(const std::string& name) const {
        auto it=std::find(names.begin(),names.end(),name);
        require(it!=names.end(),"Unknown joint: "+name);
        return int(it-names.begin());
    }
    Joints policyTorqueLimits(const YAML::Node& joints) const {
        const auto order=joints["node_order"].as<std::array<std::string,29>>();
        const auto limits=floats<29>(joints["hardware_torque_limits_node_order"]);
        Joints result{};
        for(int i=0;i<29;++i) result[nodeIndex(order[i])]=limits[i];
        return result;
    }
    void check(const State& s) const {
        for(size_t i=0;i<29;++i)
            if(!(std::isfinite(s.q[i]) && std::isfinite(s.dq[i]) && s.q[i]>=low[i] && s.q[i]<=high[i])) throw std::runtime_error("Joint position protection: " + names[i]);
    }
    Target motorTarget(const State& s, const Target& t) const {
        Target r;
        for(size_t i=0;i<29;++i) {
            require(std::isfinite(t.q[i]) && std::isfinite(t.dq[i]) && std::isfinite(t.tau[i]) && std::isfinite(t.kp[i]) && std::isfinite(t.kd[i]), "Non-finite command");
            float kp=std::clamp(t.kp[i],0.f,500.f), kd=std::clamp(t.kd[i],0.f,20.f), q=t.q[i];
            if(clip) q=g1::servoPosition(s.q[i],s.dq[i],q,kp,kd,t.torque_limit[i]);
            int m=motor[i];
            r.q[m]=q*sign[i]; r.dq[m]=t.dq[i]*sign[i]; r.tau[m]=t.tau[i]*sign[i]; r.kp[m]=kp; r.kd[m]=kd;
            r.torque_limit[m]=t.torque_limit[i];
        }
        return r;
    }
};
struct History {
    int length=0, width=0, head=0;
    bool filled=false;
    std::vector<float> data;
    History()=default;
    History(int l,int w):length(l),width(w),data(l*w) { require(l>0&&w>0,"Invalid history shape"); }
    void reset() { filled=false; head=0; }
    void push(const float* p) {
        if(!filled) {
            for(int i=0;i<length;++i) std::copy_n(p,width,data.data()+i*width);
            filled=true; head=0;
        } else { std::copy_n(p,width,data.data()+head*width); head=(head+1)%length; }
    }
    const float* at(int oldest_index) const { return data.data()+((head+oldest_index)%length)*width; }
    void flatten(float* p) const { for(int i=0;i<length;++i) std::copy_n(at(i),width,p+i*width); }
};
struct DepthFrame {
    int64_t id=0, capture_ns=0;
    bool unix_clock=true;
    cv::Mat d435, hiking;
};
using DepthPtr=std::shared_ptr<const DepthFrame>;
struct DepthSnapshot {
    std::array<DepthPtr,120> frames{};
    size_t count=0;
    DepthPtr latest() const { return count ? frames[count-1] : nullptr; }
    DepthPtr find(int64_t id) const {
        for(size_t i=count;i>0;--i) if(frames[i-1]->id==id) return frames[i-1];
        return nullptr;
    }
};
inline float patternValue(const YAML::Node& n,const std::string& name,float fallback) {
    if(!n || n.IsNull()) return fallback;
    if(n.IsScalar()) return n.as<float>();
    require(n.IsMap(),"Expected scalar or joint-name pattern map");
    for(auto kv:n) if(std::regex_search(name,std::regex(kv.first.as<std::string>()))) fallback=kv.second.as<float>();
    return fallback;
}
struct DepthProcessor {
    int dw,dh;
    float dmin,dmax,norm;
    DepthProcessor(const YAML::Node& d) {
        dw=d["output_size"][0].as<int>(); dh=d["output_size"][1].as<int>();
        dmin=value(d,"min_depth_m",.2f); dmax=value(d,"max_depth_m",5.f); norm=value(d,"norm_divisor",dmax);
        require(dw>0&&dh>0&&dmin>=0&&dmax>dmin&&norm>0,"Invalid D435 depth config");
    }
    void process(const cv::Mat& metres,DepthFrame& frame) const {
        cv::resize(metres,frame.d435,{dw,dh},0,0,cv::INTER_NEAREST);
        for(int i=0;i<dw*dh;++i) {float& x=frame.d435.ptr<float>()[i];x=std::isfinite(x)&&x>=dmin&&x<=dmax ? x/norm:0;}
    }
};

struct Policy {
    struct Term { std::string function; float scale,clip; History history; };
    std::string name;
    bool hiking=false,stand=false,depth=false,crouch=false;
    std::array<float,2> posture_command{};
    std::unique_ptr<Engine> actor,encoder;
    Joints defaults{},velocities{},kp{},kd{},scale{},last_raw{},raw{},torque_limit{};
    std::array<int,29> node_index{};
    Joints signs{};
    float action_clip=100;
    double state_max_age=.1,depth_max_age=.1;
    int depth_stride=3,depth_count=4,depth_pixels=0;
    History proprio,depth_history;
    std::vector<Term> terms;
    std::vector<int> depth_indices,depth_offsets;
    std::vector<float> obs,depth_obs;
    bool observed=false;
    YAML::Node config;
    Policy(const std::string& n,const YAML::Node& p,const YAML::Node& camera,const fs::path& root,const Robot& robot):name(n),torque_limit(robot.torque),config(p) {
        auto type=p["type"].as<std::string>();
        hiking=type.find("hiking_")==0;stand=type=="hiking_stand";
        fs::path path=root/p["path"].as<std::string>();
        if(hiking) {
            require(p["imu_source"].as<std::string>()=="torso","Hiking requires torso IMU");
            auto e=YAML::LoadFile((path/"params/env.yaml").string());
            auto init=e["scene"]["robot"]["init_state"];
            require(e["actions"].size()==1,"Hiking requires one joint-position action term");
            auto action=e["actions"].begin()->second;
            require(action["class_type"].as<std::string>().find(":JointPositionAction")!=std::string::npos && action["joint_names"].size()==1 && action["joint_names"][0].as<std::string>()==".*" && value(action,"use_default_offset",true),"Unsupported Hiking action mapping");
            for(int i=0;i<29;++i) {
                node_index[i]=i;signs[i]=1;
                defaults[i]=patternValue(init["joint_pos"],robot.names[i],0);
                velocities[i]=0;
                scale[i]=patternValue(action["scale"],robot.names[i],1);
                for(auto a:e["scene"]["robot"]["actuators"]) for(auto expr:a.second["joint_names_expr"])
                    if(std::regex_search(robot.names[i],std::regex(expr.as<std::string>()))) {
                        kp[i]=patternValue(a.second["stiffness"],robot.names[i],kp[i]);
                        kd[i]=patternValue(a.second["damping"],robot.names[i],kd[i]);
                    }
            }
            actor=std::make_unique<Engine>((path/"exported/actor.engine").string());
            encoder=std::make_unique<Engine>((path/"exported/0-depth_encoder.engine").string());
            auto observations=e["observations"]["policy"];
            for(auto kv:observations) {
                auto t=kv.second;
                if(!t.IsMap() || !t["func"] || kv.first.as<std::string>().find("depth")!=std::string::npos) continue;
                std::string fn=t["func"].as<std::string>();fn=fn.substr(fn.rfind(':')+1);
                if(fn=="generated_commands") {require(t["params"]["command_name"].as<std::string>()=="base_velocity","Unsupported command");fn="command";}
                int width=(fn=="base_ang_vel"||fn=="projected_gravity"||fn=="command")?3:29;
                require(fn=="base_ang_vel"||fn=="projected_gravity"||fn=="command"||fn=="joint_pos_rel"||fn=="joint_vel_rel"||fn=="last_action","Unsupported observation: "+fn);
                int len=value(t,"history_length",value(observations,"history_length",1));if(len==0)len=1;
                terms.push_back({fn,value(t,"scale",1.f),value(t,"clip",INFINITY),History(len,width)});
                obs.resize(obs.size()+len*width);
            }
            auto cam=e["scene"]["camera"];auto params=observations["depth_image"]["params"];
            int skip=value(params,"history_skip_frames",value(params,"time_downsample_factor",1));
            depth_count=(cam["data_histories"]["distance_to_image_plane_noised"].as<int>()-1)/skip+1;
            int frequency=camera["capture_frequency_hz"].as<int>();
            int step=int(float(frequency)/int(1/cam["update_period"].as<double>())*skip);
            depth_pixels=encoder->input().size/depth_count;
            depth_history=History(frequency,depth_pixels);
            for(int i=0;i<depth_count;++i) {int idx=frequency-1-step*(depth_count-1-i);require(idx>=0,"Hiking depth history too short");depth_indices.push_back(idx);}
            require(actor->input().size==obs.size()+encoder->output().size,"Hiking actor input shape mismatch");
            action_clip=INFINITY;
        } else {
            require(type=="leggedlab","Unknown policy type");
            auto d=YAML::LoadFile((path/"deploy.yaml").string());auto j=d["joints"];
            require(p["imu_source"].as<std::string>()=="pelvis" && d["proprio"]["imu_source"].as<std::string>()=="pelvis","LeggedLab requires pelvis IMU");
            auto names=j["policy_order"].as<std::vector<std::string>>();require(names.size()==29,"Expected 29 policy joints");
            for(int i=0;i<29;++i) {node_index[i]=robot.nodeIndex(names[i]);signs[i]=robot.sign[node_index[i]];}
            torque_limit=robot.policyTorqueLimits(j);
            defaults=floats<29>(j["default_pos"]);velocities=floats<29>(j["default_vel"]);kp=floats<29>(j["stiffness"]);kd=floats<29>(j["damping"]);
            auto a=d["action"]["scale"];if(a.IsSequence())scale=floats<29>(a);else scale.fill(a.as<float>());
            action_clip=value(d["action"],"clip",100.f);
            state_max_age=value(d["proprio"],"state_max_age_s",.1);
            proprio=History(value(p,"proprio_history_length",d["proprio"]["history_length"].as<int>()),96);obs.resize(proprio.data.size());
            fs::path model=p["model_path"] ? root/p["model_path"].as<std::string>() : path/d["model"]["file"].as<std::string>();model.replace_extension(".engine");
            if(p["engine_path"])model=root/p["engine_path"].as<std::string>();
            actor=std::make_unique<Engine>(model.string());
            require(actor->input("proprio_history").size==obs.size(),"Proprio input shape mismatch");
            depth=d["policy_type"].as<std::string>()=="depth";
            crouch=d["policy_type"].as<std::string>()=="crouch";
            if(crouch)require(actor->input("posture_command").size==2,"Crouch posture input shape mismatch");
            if(depth) {
                auto cam=YAML::Clone(d["camera"]);if(p["depth"])for(auto kv:p["depth"])cam[kv.first.as<std::string>()]=kv.second;
                depth_count=value(cam,"history_length",4);depth_stride=value(cam,"stride",3);depth_max_age=value(cam,"max_age_s",.1);
                if(cam["sample_offsets"])depth_offsets=cam["sample_offsets"].as<std::vector<int>>();
                else for(int i=0;i<depth_count;++i)depth_offsets.push_back(i*depth_stride);
                require(depth_offsets.size()==size_t(depth_count) && depth_offsets.front()==0 && depth_offsets.back()<120,"Invalid depth sample offsets");
                for(int i=1;i<depth_count;++i)require(depth_offsets[i]>depth_offsets[i-1],"Depth offsets must increase");
                depth_pixels=cam["output_size"][0].as<int>()*cam["output_size"][1].as<int>();
                require(actor->input("depth_history").size==size_t(depth_count*depth_pixels),"Depth engine shape differs from config");
            }
        }
        depth_obs.resize(depth_count*depth_pixels);
        require(actor->output(hiking ? "" : "actions").size==29,"Expected 29 actions");
        for(float s:scale)require(s!=0&&std::isfinite(s),"Invalid action scale");
    }
    Target target(const Joints& action) const {
        Target t;
        t.torque_limit=torque_limit;
        for(int i=0;i<29;++i) {int n=node_index[i];t.q[n]=(defaults[i]+scale[i]*std::clamp(action[i],-action_clip,action_clip))*signs[i];t.dq[n]=velocities[i]*signs[i];t.kp[n]=kp[i];t.kd[n]=kd[i];}
        return t;
    }
    void reset() {posture_command.fill(0);for(auto& t:terms)t.history.reset();proprio.reset();depth_history.reset();observed=false;last_raw.fill(0);}
    double depthAge(const DepthSnapshot& ds) const {
        auto latest=ds.latest();
        return latest ? (latest->unix_clock?walltime():monotime())-latest->capture_ns*1e-9 : INFINITY;
    }
    bool ready(const State& s,const DepthSnapshot& ds) const {
        if(!observed)return false;
        if(!hiking && monotime()-s.received>state_max_age)return false;
        if(!depth)return true;
        auto latest=ds.latest();if(!latest)return false;
        for(int offset:depth_offsets)if(!ds.find(latest->id-offset))return false;
        return true;
    }
    void observe(const State& s,const Vec3& command,const Target* nominal,const Target* last_sent,bool exclusive,const DepthSnapshot& ds) {
        auto g=gravity(hiking?s.torso:s.pelvis);auto gyro=hiking?s.torso_gyro:s.pelvis_gyro;
        if(hiking) {
            size_t cursor=0;std::array<float,29> frame{};
            for(auto& t:terms) {
                for(int i=0;i<t.history.width;++i) {
                    float x=0;
                    if(t.function=="base_ang_vel")x=gyro[i];
                    else if(t.function=="projected_gravity")x=g[i];
                    else if(t.function=="command")x=command[i];
                    else if(t.function=="joint_pos_rel")x=s.q[i]-defaults[i];
                    else if(t.function=="joint_vel_rel")x=s.dq[i];
                    else if(t.function=="last_action")x=last_sent?(last_sent->q[i]-defaults[i])/scale[i]:0;
                    frame[i]=std::clamp(x,-t.clip,t.clip)*t.scale;
                }
                t.history.push(frame.data());t.history.flatten(obs.data()+cursor);cursor+=t.history.data.size();
            }
            if(stand)std::fill(depth_obs.begin(),depth_obs.end(),0);
            else {
                auto latest=ds.latest();require(latest && latest->hiking.total()==size_t(depth_pixels),"Hiking depth frame unavailable");
                depth_history.push(latest->hiking.ptr<float>());
                for(int i=0;i<depth_count;++i)std::copy_n(depth_history.at(depth_indices[i]),depth_pixels,depth_obs.data()+i*depth_pixels);
            }
        } else {
            std::array<float,96> frame{};
            std::copy(gyro.begin(),gyro.end(),frame.begin());std::copy(g.begin(),g.end(),frame.begin()+3);std::copy(command.begin(),command.end(),frame.begin()+6);
            for(int i=0;i<29;++i) {
                int n=node_index[i];frame[9+i]=s.q[n]*signs[i]-defaults[i];frame[38+i]=s.dq[n]*signs[i]-velocities[i];
                frame[67+i]=exclusive?last_raw[i]:(nominal?(nominal->q[n]*signs[i]-defaults[i])/scale[i]:0);
            }
            for(float f:frame)require(std::isfinite(f),"Invalid proprioception");
            proprio.push(frame.data());proprio.flatten(obs.data());
        }
        observed=true;
    }
    Target infer(const State& s,const DepthSnapshot& ds) {
        if(!ready(s,ds))throw std::runtime_error(name+": observation/depth history not ready or stale");
        if(hiking) {
            std::copy(depth_obs.begin(),depth_obs.end(),encoder->input().data);encoder->run();
            auto& input=actor->input();std::copy(obs.begin(),obs.end(),input.data);std::copy_n(encoder->output().data,encoder->output().size,input.data+obs.size());
        } else {
            std::copy(obs.begin(),obs.end(),actor->input("proprio_history").data);
            if(crouch)std::copy(posture_command.begin(),posture_command.end(),actor->input("posture_command").data);
            if(depth) {
                for(int i=0;i<depth_count;++i) {
                    auto f=ds.find(ds.latest()->id-depth_offsets[i]);require(bool(f),"Missing captured depth frame");
                    std::copy_n(f->d435.ptr<float>(),depth_pixels,depth_obs.data()+i*depth_pixels);
                }
                std::copy(depth_obs.begin(),depth_obs.end(),actor->input("depth_history").data);
            }
        }
        actor->run();std::copy_n(actor->output(hiking ? "" : "actions").data,29,raw.begin());
        for(float x:raw)require(std::isfinite(x),"Non-finite policy output");
        return target(raw);
    }
};
