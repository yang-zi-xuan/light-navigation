#include "robomimic/planner.h"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>

namespace rm {
namespace {
constexpr int kQpos = 36;            // 7 root + 29 joints
constexpr int kLookAhead = 2;        // official motion_look_ahead_steps
constexpr int kBlend = 8;            // official splice blend width
constexpr double kDefaultHeight = 0.788740;
const std::array<Eigen::Vector3d,3> kOffsets{Eigen::Vector3d(.18,-.025,0),Eigen::Vector3d(.18,.025,0),Eigen::Vector3d(0,0,.35)};

Frame lerp(const Frame& a,const Frame& b,double w) {
    Frame f;
    for(int k=0;k<29;++k){f.q[k]=a.q[k]+w*(b.q[k]-a.q[k]);f.dq[k]=a.dq[k]+w*(b.dq[k]-a.dq[k]);}
    f.p=(1-w)*a.p+w*b.p;f.rot=a.rot.normalized().slerp(w,b.rot.normalized());return f;
}
Frame sampleAt(const Window& motion,double index) {
    int last=static_cast<int>(motion.size())-1;
    int f0=std::min(static_cast<int>(std::floor(index)),last),f1=std::min(f0+1,last);
    f0=std::max(f0,0);
    return lerp(motion[f0],motion[f1],std::clamp(index-f0,0.,1.));
}
double bodyYaw(const State& state) {
    const auto& q = state.quat;
    const auto rotation = Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized().toRotationMatrix();
    return std::atan2(rotation(1,0), rotation(0,0));
}

bool isStatic(int mode) { return mode==0 || mode==4 || mode==5 || mode==6 || mode==7 || mode==9; }

Eigen::Vector3d withinNorm(const Eigen::Vector3d& v, double limit) {
    const double length = v.norm();
    return length > limit ? Eigen::Vector3d(v * (limit / length)) : v;
}

Eigen::Vector3d rotationVector(const Eigen::Quaterniond& q) {
    const Eigen::AngleAxisd aa(q.normalized());
    return aa.angle()*aa.axis();
}

std::array<bool,2> enabledSides(const Json& cfg, const char* key) {
    const auto sides=cfg.value(key,Json::object());
    require(sides.is_object(),std::string(key)+" must be an object");
    return {sides.value("left",false),sides.value("right",false)};
}
}

SonicPlanner::SonicPlanner(const std::string& config,int threads,const std::string& backend):cfg_(readAssetConfig(config, {"planner", "planner_engine", "xml"})) {
    const std::string model=cfg_.at("planner");
    require(sha256(model)==cfg_.at("planner_sha256"),"Planner digest mismatch");
    if(backend=="tensorrt" && cfg_.contains("planner_engine")) {
        // Proof file binds the engine to this exact planner_sonic.onnx (see scripts/build_planner_trt.sh).
        session_=trtSession(cfg_.at("planner_engine").get<std::string>(),cfg_.at("planner_sha256").get<std::string>(),false);
        backend_="tensorrt";
    } else {
        session_=onnxSession(model,cfg_.value("planner_threads",threads));
        backend_="onnx";
    }
    std::cout<<"SONIC planner backend="<<backend_<<(backend=="tensorrt" && backend_=="onnx"
        ?" (no validated planner engine in planner.json; run tools/build_planner_trt.sh)":"")<<std::endl;
    auto& in=session_->inputs;auto& out=session_->outputs;
    require(in.at("context_mujoco_qpos").f.size()==4*kQpos && in.at("mode").i.size()==1 && in.at("target_vel").f.size()==1
            && in.at("movement_direction").f.size()==3 && in.at("facing_direction").f.size()==3 && in.at("random_seed").i.size()==1
            && in.at("height").f.size()==1 && in.at("has_specific_target").i.size()==1 && in.at("allowed_pred_num_tokens").i.size()==11,
            "Planner input contract");
    require(out.at("mujoco_qpos").f.size()==64*kQpos && out.at("num_pred_frames").i.size()==1,"Planner output contract");
    char err[2048]{};model_.reset(mj_loadXML(cfg_.at("xml").get<std::string>().c_str(),nullptr,err,sizeof(err)));
    require(bool(model_),std::string("Planner FK MJCF: ")+err);require(model_->nq==kQpos,"Planner FK must be floating G1/29");
    data_.reset(mj_makeData(model_.get()));
    const auto& motors = cfg_.at("motor_names");
    require(motors.size() == Joints{}.size(), "Expected 29 planner motor names");
    for (const auto& name : motors) {
        const int id = mj_name2id(model_.get(), mjOBJ_JOINT, name.get<std::string>().c_str());
        require(id >= 0, "Unknown FK joint");
        qids_.push_back(model_->jnt_qposadr[id]);
    }
    const char* names[]={"pelvis","left_wrist_yaw_link","right_wrist_yaw_link","torso_link"};
    for(int k=0;k<4;++k){bodies_[k]=mj_name2id(model_.get(),mjOBJ_BODY,names[k]);require(bodies_[k]>=0,std::string("Unknown FK body ")+names[k]);}
    // Official defaults: allowed tokens [1,1,1,1,1,1,0,...], no specific target, seed 1234.
    auto& tokens=in.at("allowed_pred_num_tokens").i;std::fill(tokens.begin(),tokens.end(),0);std::fill(tokens.begin(),tokens.begin()+6,1);
    in.at("random_seed").i[0]=cfg_.value("seed",1234);
}
SonicPlanner::~SonicPlanner(){stop();}

Window SonicPlanner::infer(const PlannerCommand& c,const std::array<float,4*kQpos>& context) {
    auto& in=session_->inputs;
    std::copy(context.begin(),context.end(),in.at("context_mujoco_qpos").f.begin());
    in.at("mode").i[0]=c.mode;in.at("target_vel").f[0]=c.speed;in.at("height").f[0]=c.height;
    for(int k=0;k<3;++k){in.at("movement_direction").f[k]=c.move[k];in.at("facing_direction").f[k]=c.facing[k];}
    double start=now();session_->run();lastInferenceMs=(now()-start)*1000;
    const auto& qpos=session_->outputs.at("mujoco_qpos").f;
    const int n30=static_cast<int>(session_->outputs.at("num_pred_frames").i[0]);
    require(n30>=2 && n30<=64,"Planner frame count");
    // 30 Hz -> 50 Hz, as ResampleGeneratedSequence50Hz.
    auto raw=[&](int f) {
        Frame r;const float* x=qpos.data()+f*kQpos;r.p=Eigen::Vector3d(x[0],x[1],x[2]);
        r.rot=Eigen::Quaterniond(x[3],x[4],x[5],x[6]).normalized();for(int k=0;k<29;++k)r.q[k]=x[7+k];return r;
    };
    const int n50=static_cast<int>(std::floor(n30/30.*50));
    Window out(n50);
    for(int f=0;f<n50;++f) {double t30=f/50.*30;int f0=static_cast<int>(std::floor(t30));out[f]=lerp(raw(f0),raw(std::min(f0+1,n30-1)),t30-f0);}
    for(int f=0;f+1<n50;++f)for(int k=0;k<29;++k)out[f].dq[k]=(out[f+1].q[k]-out[f].q[k])*50;
    if(n50>1)out.back().dq=out[n50-2].dq;
    for(const auto& f:out)validate(f);
    return out;
}

void SonicPlanner::start(const State& s) {
    stop();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        initial_.fill(0);
        for(int n=0;n<4;++n){float* x=initial_.data()+n*kQpos;x[2]=kDefaultHeight;x[3]=1;for(int k=0;k<29;++k)x[7+k]=s.q[k];}
        motion_.clear();frame_=0;hasPending_=false;command_=last_=PlannerCommand{};sinceReplan_=0;error_.clear();
    }
    running_=true;worker_=std::thread([this]{loop();});
}
bool SonicPlanner::ready() const {std::lock_guard<std::mutex> lock(mutex_);return !motion_.empty();}
void SonicPlanner::halt() {running_=false;wake_.notify_all();}
void SonicPlanner::stop() {
    halt();
    if(worker_.joinable())worker_.join();
}
void SonicPlanner::setCommand(const PlannerCommand& c) {std::lock_guard<std::mutex> lock(mutex_);command_=c;}
std::string SonicPlanner::error() const {std::lock_guard<std::mutex> lock(mutex_);return error_;}

void SonicPlanner::loop() {
    try {
        std::array<float,4*kQpos> context;
        {std::lock_guard<std::mutex> lock(mutex_);context=initial_;}
        Window first=infer(PlannerCommand{},context);
        std::lock_guard<std::mutex> lock(mutex_);
        if(!running_)return;
        motion_=std::move(first);frame_=0;
    } catch(const std::exception& e) {
        std::lock_guard<std::mutex> lock(mutex_);error_=std::string("Planner start: ")+e.what();running_=false;return;
    }
    const double dt=.1;  // official planner_dt_
    double next=now();
    while(running_) {
        next+=dt;
        {std::unique_lock<std::mutex> lock(mutex_);wake_.wait_until(lock,std::chrono::steady_clock::time_point(
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(next))),[this]{return !running_.load();});}
        if(!running_)break;
        PlannerCommand c;Window motion;int gen=0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if(motion_.empty() || hasPending_)continue;
            c=command_;
            // Official replan rule: mode/facing/height change always; speed/direction change or the periodic timer
            // only while moving. Periodic interval 1 s (0.5 s for slow walk, 0.1 s for run).
            sinceReplan_+=dt;
            double interval=c.mode==int(PlannerMode::Run)?.1:(c.mode==int(PlannerMode::SlowWalk) && c.speed>0?.5:1.);
            bool timer=sinceReplan_>=interval;if(timer)sinceReplan_=0;
            bool need=c.mode!=last_.mode || c.facing!=last_.facing || c.height!=last_.height;
            if(!need && !isStatic(c.mode) && (c.speed!=last_.speed || c.move!=last_.move || (timer && c.speed!=0)))need=true;
            if(!need)continue;
            last_=c;motion=motion_;gen=frame_+kLookAhead;
        }
        try {
            // Context: 4 frames at 30 Hz from the tracked timeline, starting at the look-ahead frame.
            std::array<float,4*kQpos> context{};
            for(int n=0;n<4;++n) {
                Frame f=sampleAt(motion,gen+n*50./30.);float* x=context.data()+n*kQpos;
                for(int k=0;k<3;++k)x[k]=f.p[k];
                x[3]=f.rot.w();x[4]=f.rot.x();x[5]=f.rot.y();x[6]=f.rot.z();
                for(int k=0;k<29;++k)x[7+k]=f.q[k];
            }
            Window plan=infer(c,context);
            std::lock_guard<std::mutex> lock(mutex_);
            // gen is relative to the snapshot; translate to the live timeline (it is only rebased on splice).
            if(std::getenv("RM_PLANNER_DEBUG"))std::cerr<<"[planner] replan mode="<<c.mode<<" gen="<<gen<<" frames="<<plan.size()
                <<" root0="<<plan.front().p.transpose()<<" rootN="<<plan.back().p.transpose()<<" motion_len="<<motion.size()<<std::endl;
            pending_=std::move(plan);pendingGen_=gen;hasPending_=true;
        } catch(const std::exception& e) {
            std::lock_guard<std::mutex> lock(mutex_);error_=std::string("Planner: ")+e.what();running_=false;
        }
    }
}

void SonicPlanner::splice() {
    // Rebase so frame_ becomes 0 and blend the new plan in from pendingGen_ (official CurrentFrameAdvancement).
    const int length=pendingGen_-frame_+static_cast<int>(pending_.size());
    if(length>0) {
        const int blendStart=std::max(0,pendingGen_-frame_);
        Window merged(length);
        for(int f=0;f<length;++f) {
            int oldIndex=std::clamp(f+frame_,0,static_cast<int>(motion_.size())-1);
            int newIndex=std::clamp(f+frame_-pendingGen_,0,static_cast<int>(pending_.size())-1);
            double w=std::clamp(double(f-blendStart)/kBlend,0.,1.);
            merged[f]=lerp(motion_[oldIndex],pending_[newIndex],w);
        }
        motion_=std::move(merged);frame_=0;
    }
    hasPending_=false;pending_.clear();
}

Window SonicPlanner::advance(const std::vector<int>& steps) {
    std::lock_guard<std::mutex> lock(mutex_);
    require(error_.empty(),error_);
    if(motion_.empty())return {};
    if(hasPending_)splice();
    const int last=static_cast<int>(motion_.size())-1;
    Window window;window.reserve(steps.size());
    for(int s:steps) {
        Frame f=motion_[std::clamp(frame_+s,0,last)];
        if(frame_+s>last)f.dq.fill(0);
        window.push_back(f);
    }
    frame_=std::min(frame_+1,last);  // hold the last frame, as the official player clamps
    return window;
}

ThreePoint SonicPlanner::threePoint(const Frame& frame) {
    for(int k=0;k<7;++k)data_->qpos[k]=k==3?1:0;
    for(int k=0;k<29;++k)data_->qpos[qids_[k]]=frame.q[k];
    mj_kinematics(model_.get(),data_.get());
    auto pos=[&](int b){return Eigen::Vector3d(data_->xpos+3*bodies_[b]);};
    auto rot=[&](int b){const double* q=data_->xquat+4*bodies_[b];return Eigen::Quaterniond(q[0],q[1],q[2],q[3]).normalized();};
    // Root frame = pelvis body (identity floating base, so only its offset matters).
    const Eigen::Quaterniond root=rot(0);const Eigen::Vector3d origin=pos(0);
    ThreePoint t;
    for(int k=0;k<3;++k) {
        const int b=k+1;Eigen::Quaterniond r=rot(b);
        t.p[k]=root.conjugate()*(pos(b)+r*kOffsets[k]-origin);t.q[k]=(root.conjugate()*r).normalized();
    }
    return t;
}

TargetServer::TargetServer(int port) {
    socket_=::socket(AF_INET,SOCK_DGRAM,0);require(socket_>=0,"Target socket");
    timeval timeout{0,200000};setsockopt(socket_,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
    sockaddr_in addr{};addr.sin_family=AF_INET;addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);addr.sin_port=htons(port);
    if(::bind(socket_,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))!=0){::close(socket_);throw std::runtime_error("Cannot bind target port "+std::to_string(port));}
    running_=true;
    worker_=std::thread([this] {
        std::vector<char> buffer(65536);
        while(running_) {
            ssize_t n=::recv(socket_,buffer.data(),buffer.size(),0);
            if(n<=0)continue;
            try {
                std::lock_guard<std::mutex> lock(mutex_);
                latest_=parse(std::string(buffer.data(),n),latest_);latest_.stamp=now();
            } catch(const std::exception& e) {std::cerr<<"[targets] ignored packet: "<<e.what()<<std::endl;}
        }
    });
}
TargetServer::~TargetServer(){running_=false;if(worker_.joinable())worker_.join();if(socket_>=0)::close(socket_);}
TargetPacket TargetServer::latest() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_;
}
void TargetServer::discard() {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = {};
}
TargetPacket TargetServer::parse(const std::string& text,const TargetPacket& previous) {
    Json j=Json::parse(text);TargetPacket p=previous;p.release=j.value("release",false);
    const char* keys[]={"left","right","head"};
    for(int k=0;k<3;++k) {
        if(!j.contains(keys[k]))continue;
        auto v=j.at(keys[k]).get<std::vector<double>>();require(v.size()==3 || v.size()==7,std::string("Bad ")+keys[k]);
        for(double x:v)require(std::isfinite(x),"Non-finite target");
        Eigen::Vector3d position(v[0],v[1],v[2]);require(position.norm()<1.5,"Target outside 1.5 m");
        p.target.p[k]=position;p.has[k]=true;
        if(v.size()==7) {Eigen::Quaterniond q(v[3],v[4],v[5],v[6]);require(q.norm()>.5,"Bad target quaternion");p.target.q[k]=q.normalized();p.hasRot[k]=true;}
    }
    if(j.contains("move")) {
        auto m=j.at("move").get<std::vector<double>>();require(m.size()==3,"move needs [fwd,left,yaw]");
        for(int k=0;k<3;++k){require(std::isfinite(m[k]),"Non-finite move");p.move[k]=std::clamp(m[k],-1.,1.);}
        p.hasMove=true;p.moveStamp=now();
    }
    if(p.release)p.has={false,false,false},p.hasRot={false,false,false};
    return p;
}

PlannerDriver::PlannerDriver(SonicPlanner& planner, Policy& sonic)
    : planner_(planner), sonic_(sonic),
      feedbackEnabled_(enabledSides(planner.config(),"stationary_palm_feedback")),
      poseFeedbackEnabled_(enabledSides(planner.config(),"stationary_pose_feedback")) {}

void PlannerDriver::start(const State& s,const Output& current) {
    teleop_=false;facing_=0;waiting_=0;
    initialYaw_ = bodyYaw(s);
    lastVelocityTick_ = 0;
    wasMoving_ = false;
    sonic_.reset(current);
    planner_.start(s);
}
void PlannerDriver::tick(const State& s,const Eigen::Vector3d& stick,const TargetPacket* packet,Output& output) {
    const auto& cfg=planner_.config();
    const double dead=cfg.value("dead_zone",.1),pi=std::acos(-1.);
    if(std::abs(stick[2])>dead)facing_+=cfg.value("yaw_rate",1.)*.02*stick[2];
    PlannerCommand command;command.facing=Eigen::Vector3d(std::cos(facing_),std::sin(facing_),0);
    if(std::abs(stick[0])>=dead || std::abs(stick[1])>=dead) {
        // Official gamepad mapping: direction binned to 45 deg relative to facing, slow walk at a fixed speed.
        double angle=std::round(std::atan2(stick[1],stick[0])/(pi/4))*(pi/4)+facing_;
        command.mode=int(PlannerMode::SlowWalk);command.speed=cfg.value("walk_speed",.4);
        command.move=Eigen::Vector3d(std::cos(angle),std::sin(angle),0);
    }
    track(s, command, packet, command.mode==int(PlannerMode::Idle) && std::abs(stick.z())<=dead, output);
}

void PlannerDriver::tickVelocity(const State& s, const Eigen::Vector3d& velocity, double time,
                                 const TargetPacket* packet, Output& output) {
    require(velocity.allFinite(), "Invalid SI velocity");
    const double yaw = bodyYaw(s) - initialYaw_;
    const double dt = lastVelocityTick_ > 0 ? std::clamp(time-lastVelocityTick_, 0., .05) : .02;
    lastVelocityTick_ = time;
    const double speed = velocity.head<2>().norm();
    const bool moving = speed > 1e-6 || std::abs(velocity.z()) > 1e-6;
    if (moving && !wasMoving_) facing_ = yaw;
    if (moving) facing_ += velocity.z()*dt;
    if (!moving && wasMoving_) facing_ = yaw;
    wasMoving_ = moving;

    PlannerCommand command;
    command.facing = Eigen::Vector3d(std::cos(facing_), std::sin(facing_), 0);
    if (speed > 1e-6) {
        const double direction = yaw + std::atan2(velocity.y(), velocity.x());
        command.mode = int(PlannerMode::SlowWalk);
        command.speed = speed;
        command.move = Eigen::Vector3d(std::cos(direction), std::sin(direction), 0);
    }
    track(s, command, packet, !moving, output);
}

Eigen::Vector3d PalmPositionReference::advance(const Eigen::Vector3d& goal, const Eigen::Vector3d& measured,
        const Eigen::Quaterniond& measuredAttitude, std::optional<std::uint32_t> tick,
        const Eigen::Vector3d& sent, Eigen::Quaterniond& nominalAttitude) {
    // Metres. A blocked hand can consume only one increment of reference travel.
    constexpr double progress = .003, travelBudget = .025, maxCorrection = .24;
    constexpr double settleDistance = .007, gainPerTick = 2. * .02;  // 2/s at 50 Hz
    const bool changed = !active_ || (goal-goal_).squaredNorm() > 1e-12;
    const Eigen::Vector3d error = goal-measured;
    const double distance = error.norm();
    if (changed) settled_ = false;
    for (int axis=0; axis<3; ++axis) {
        const int sign=(error[axis]>0)-(error[axis]<0);
        // A lateral oscillation cannot re-arm the blocked normal. Repeated goals
        // on the same side also retain that axis's high-water mark. Reversal
        // immediately permits retreat.
        if (!active_ || sign!=direction_[axis] ||
            sign*(measured[axis]-progressPose_[axis])>=progress) {
            direction_[axis]=sign;
            progressPose_[axis]=measured[axis];
            progressRef_[axis]=sent[axis];
        }
    }
    if (!settled_) {
        attitude_ = measuredAttitude;
        settled_ = distance < settleDistance;
    }
    nominalAttitude = attitude_;
    active_ = true;
    goal_ = goal;
    if (tick && lastTick_ == tick) return Eigen::Vector3d::Zero();
    lastTick_ = tick;

    const Eigen::Vector3d proposed = sent+gainPerTick*error;
    Eigen::Vector3d next = proposed;
    // The reference may start farther from a new goal. Only inward travel is
    // allowed there. Keep the correction bounded even when the policy saturates.
    const double radius = std::max(maxCorrection, (sent-goal).norm());
    if ((next-goal).norm() > radius) next = goal+radius*(next-goal).normalized();
    const Eigen::Vector3d travel = next-progressRef_;
    if (travel.norm() > travelBudget) next = progressRef_+travelBudget*travel.normalized();
    limited_ = (next-proposed).squaredNorm()>1e-14;
    return next-sent;
}

void StationaryPalmPose::AxisBudget::integrate(const Eigen::Vector3d& error,
        const Eigen::Vector3d& increment, double progress, double travel, double maxNorm) {
    const Eigen::Vector3d proposed=offset+increment;
    Eigen::Vector3d next=proposed;
    for (int k=0; k<3; ++k) {
        const double distance=std::abs(error[k]);
        if (best[k]-distance >= progress) {
            best[k]=distance;
            anchor[k]=offset[k];
        }
        next[k]=std::clamp(next[k],anchor[k]-travel,anchor[k]+travel);
    }
    offset=withinNorm(next,maxNorm);
    limited = (offset-proposed).squaredNorm()>1e-14;
}

const char* StationaryPalmPose::state() const {
    if (!armed_) return "inactive";
    if (withdrawn_) return "withdrawn";
    return holding_ ? "correcting" : "waiting_for_settle";
}

void StationaryPalmPose::adjust(Eigen::Vector3d& desired, Eigen::Quaterniond& orientation,
        const ThreePoint& sent, const ThreePoint& measured, int side,
        double step, std::optional<std::uint32_t> tick, double sampleTime) {
    if (!armed_ || (desired-goal_).squaredNorm()>1e-12 ||
        orientation.angularDistance(attitude_)>1e-6) {
        goal_=desired;
        attitude_=orientation;
        armed_=true;
        holding_=false;
        nearSamples_=0;
        withdrawn_=false;
    }
    if (withdrawn_) return;
    const std::uint32_t delta=tick && lastTick_ ? *tick-*lastTick_ : 0;
    const bool fresh=tick && std::isfinite(sampleTime) && (!lastTick_ ||
        (delta!=0 && delta<(std::uint32_t{1}<<31) && sampleTime>lastTime_));
    if (fresh) {
        if (sampleTime-lastTime_>.1) nearSamples_=0;
        lastTick_=tick;
        lastTime_=sampleTime;
    }
    const Eigen::Vector3d posError=goal_-measured.p[side];
    const Eigen::Vector3d rotError=rotationVector(attitude_*measured.q[side].conjugate());
    const bool valid=posError.allFinite() && rotError.allFinite();
    if (!holding_) {
        if (!fresh || !valid || (sent.p[side]-goal_).norm()>1e-6 ||
            sent.q[side].angularDistance(attitude_)>1e-6 ||
            posError.norm()>.040 || rotError.norm()>.23) {
            nearSamples_=0;
            return;
        }
        if (++nearSamples_<12) return;
        position_=AxisBudget{};
        rotation_=AxisBudget{};
        position_.best=posError.cwiseAbs();
        rotation_.best=rotError.cwiseAbs();
        entryDistance_=posError.norm();
        entryAngle_=rotError.norm();
        holding_=true;
    }
    if (fresh && valid) {
        // Withdraw to the original rate-limited pose for the rest of this
        // goal if the measured error degrades from its entry value.
        if (posError.norm()>entryDistance_+.012 || rotError.norm()>entryAngle_+.07) {
            withdrawn_=true;
            return;
        }
        // Only the 50 Hz encoder reference is trimmed. A blocked axis has a
        // fixed allowance relative to the last measured error improvement.
        position_.integrate(posError,withinNorm(.028*posError,std::min(step,.001)),.0015,.010,.075);
        rotation_.integrate(rotError,withinNorm(.014*rotError,.006),.010,.065,.28);
    }
    desired=goal_+position_.offset;
    const double angle=rotation_.offset.norm();
    if (angle>1e-12)
        orientation=(Eigen::AngleAxisd(angle,rotation_.offset/angle)*attitude_).normalized();
}

void PlannerDriver::track(const State& s, const PlannerCommand& command,
                          const TargetPacket* packet, bool stationary, Output& output) {
    applied_ = command;
    planner_.setCommand(command);
    const Window window=planner_.advance(sonic_.futureSteps());
    if(window.empty()) {  // first plan still running: keep sending the previous command (at most 2 s)
        require(++waiting_<=100,"Planner first plan took longer than 2 s");
        return;
    }
    // Upper body: planner arms (G1 encoder mode) until targets arrive, then VR 3-point teleop mode.
    const ThreePoint planned=planner_.threePoint(window.front());
    const bool wanted=packet && !packet->release && (packet->has[0] || packet->has[1] || packet->has[2]);
    if(!teleop_ && wanted) {
        teleop_=true;sent_=planned;
        for(auto& palm:palms_) palm.reset();
        for(auto& pose:poses_) pose.reset();
    }
    if(teleop_) {
        ThreePoint desired=planned;
        if(wanted)for(int k=0;k<3;++k) {
            if(packet->has[k])desired.p[k]=packet->target.p[k];
            if(packet->hasRot[k])desired.q[k]=packet->target.q[k];
        }
        // Rate-limit the sent target so sparse jumps from the sender become smooth reaches.
        const auto& cfg = planner_.config();
        const double step=cfg.value("target_speed",.6)*.02,turn=cfg.value("target_turn",3.)*.02;
        bool settled=true;
        Frame jointFrame;
        jointFrame.q = s.q;
        const auto measured = planner_.threePoint(jointFrame);
        for(int k=0;k<3;++k) {
            const double pointStep = wanted && packet->speed[k] > 0 ?
                std::min(step, packet->speed[k]*.02) : step;
            if (k<2) {
                if (poseFeedbackEnabled_[k] && stationary && wanted && packet->has[k] && packet->hasRot[k])
                    poses_[k].adjust(desired.p[k],desired.q[k],sent_,measured,k,pointStep,s.feedbackTick,s.feedbackTime);
                else poses_[k].reset();
            }
            Eigen::Vector3d d=desired.p[k]-sent_.p[k];
            // For a position-only stationary palm request the learned teleop policy can
            // settle far from its VR reference. Servo that reference using measured FK.
            const bool positionOnly = k<2 && feedbackEnabled_[k] && wanted && packet->has[k] && !packet->hasRot[k] &&
                stationary;
            if(positionOnly) {
                d=palms_[k].advance(desired.p[k],measured.p[k],measured.q[k],s.feedbackTick,sent_.p[k],desired.q[k]);
            } else if(k<2) palms_[k].reset();
            if(d.norm()>pointStep){d*=pointStep/d.norm();settled=false;}
            sent_.p[k]+=d;
            double angle=sent_.q[k].angularDistance(desired.q[k]);
            if(angle>turn){sent_.q[k]=sent_.q[k].slerp(turn/angle,desired.q[k]).normalized();settled=false;}
            else sent_.q[k]=desired.q[k];
        }
        if(!wanted && settled)teleop_=false;  // released and back on the planner arms
    }
    sonic_.stepPlanner(s,window,teleop_?&sent_:nullptr,output);
}
}
