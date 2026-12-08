#include "control.hpp"
#include "recording.hpp"
#include "fsq_recover.hpp"
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/g1/audio/g1_audio_client.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/IMUState_.hpp>
#include <unitree/idl/go2/WirelessController_.hpp>
#include <zmq.h>
#include <atomic>
#include <csignal>
#include <ctime>
#include <memory>
#include <mutex>
#include <numeric>
#include <thread>
#include <unistd.h>

using namespace unitree::robot;
using unitree_hg::msg::dds_::LowCmd_;
using unitree_hg::msg::dds_::LowState_;
using unitree_hg::msg::dds_::IMUState_;
using unitree_go::msg::dds_::WirelessController_;
static const std::array<std::string,2> fsq_names{"fsq_recover","fsq_stand2lie"};
static volatile std::sig_atomic_t interrupted=0;
static void signalHandler(int) { interrupted=1; }
static uint32_t crc(const LowCmd_& cmd) {
    uint32_t result=0xffffffff;
    const auto* bytes=reinterpret_cast<const unsigned char*>(&cmd);
    for(size_t i=0;i<sizeof(cmd)/4-1;++i) {
        uint32_t word;std::memcpy(&word,bytes+i*4,4);
        for(uint32_t bit=0x80000000;bit;bit>>=1) {
            bool top=result&0x80000000;result<<=1;if(top)result^=0x04c11db7;
            if(word&bit)result^=0x04c11db7;
        }
    }
    return result;
}
static std::string ddsTopic(const YAML::Node& n) {auto s=n.as<std::string>();return s[0]=='/'?"rt"+s:s;}
static int button(const std::string& name) {
    auto separator=name.find('+');
    if(separator!=std::string::npos)return button(name.substr(0,separator))|button(name.substr(separator+1));
    static const std::vector<std::string> names={"R1","L1","start","select","R2","L2","F1","F2","A","B","X","Y","up","right","down","left"};
    auto p=std::find(names.begin(),names.end(),name);require(p!=names.end(),"Unknown joystick button");return 1<<(p-names.begin());
}

class Camera {
    DepthProcessor processor_;
    std::string address_;
    std::atomic<bool> quit_{false};
    std::thread worker_;
    std::mutex mutex_;
    DepthSnapshot data_;
    std::exception_ptr error_;
    void loop() {
        void* context=zmq_ctx_new();void* socket=zmq_socket(context,ZMQ_SUB);
        int zero=0;zmq_setsockopt(socket,ZMQ_LINGER,&zero,sizeof(zero));
        zmq_setsockopt(socket,ZMQ_SUBSCRIBE,"",0);
        try {
            require(zmq_connect(socket,address_.c_str())==0,"Cannot connect depth stream");
            while(!quit_) {
                zmq_pollitem_t item{socket,0,ZMQ_POLLIN,0};
                if(zmq_poll(&item,1,20)<=0)continue;
                zmq_msg_t header,payload;zmq_msg_init(&header);zmq_msg_init(&payload);
                if(zmq_msg_recv(&header,socket,0)<0){zmq_msg_close(&header);zmq_msg_close(&payload);continue;}
                bool multipart=zmq_msg_more(&header);
                std::string text(static_cast<const char*>(zmq_msg_data(&header)),zmq_msg_size(&header));zmq_msg_close(&header);
                require(multipart,"Depth stream requires metadata and image parts");
                int received=zmq_msg_recv(&payload,socket,0);
                std::vector<unsigned char> bytes;
                if(received>=0) {auto p=static_cast<const unsigned char*>(zmq_msg_data(&payload));bytes.assign(p,p+zmq_msg_size(&payload));}
                bool extra=zmq_msg_more(&payload);zmq_msg_close(&payload);
                require(received>=0&&!extra,"Invalid multipart depth image");
                auto meta=YAML::Load(text);
                require(meta["version"].as<int>()==1 && meta["dtype"].as<std::string>()=="uint16","Unsupported depth protocol");
                int w=meta["width"].as<int>(),h=meta["height"].as<int>();
                require(w>0&&h>0&&bytes.size()==size_t(w*h*2),"Invalid depth image size");
                auto f=std::make_shared<DepthFrame>();f->id=meta["frame_id"].as<int64_t>();f->capture_ns=meta["capture_time_ns"].as<int64_t>();
                auto clock=meta["clock"].as<std::string>();require(clock=="unix_time"||clock=="monotonic","Unsupported camera clock");f->unix_clock=clock=="unix_time";
                cv::Mat raw(h,w,CV_16UC1,bytes.data()),metres;
                raw.convertTo(metres,CV_32F,meta["depth_scale"].as<float>());
                processor_.process(metres,*f);
                std::lock_guard<std::mutex> guard(mutex_);
                if(data_.count && f->id<=data_.latest()->id)continue;
                if(data_.count==data_.frames.size()) {std::move(data_.frames.begin()+1,data_.frames.end(),data_.frames.begin());--data_.count;}
                data_.frames[data_.count++]=std::move(f);
            }
        } catch(...) {std::lock_guard<std::mutex> guard(mutex_);error_=std::current_exception();}
        zmq_close(socket);zmq_ctx_term(context);
    }
public:
    Camera(DepthProcessor p,std::string address):processor_(std::move(p)),address_(std::move(address)) {worker_=std::thread([this]{loop();});}
    ~Camera(){quit_=true;worker_.join();}
    DepthSnapshot snapshot() {std::lock_guard<std::mutex> guard(mutex_);if(error_)std::rethrow_exception(error_);return data_;}
};

struct Sample {
    double total=0,infer=0,frame_age=0;
    int active=0;
    bool transition=false,cold=false;
    int64_t time_ns=0;
    uint64_t command_index=0;
    uint32_t clip_mask=0;
    Joints q{},dq{},tau_est{};
    Target requested{},sent{};
};
class Reports {
    std::array<Sample,2048> queue_{};
    std::atomic<size_t> write_{0},read_{0};
    std::atomic<bool> quit_{false};
    double interval_,deadline_;
    const Robot& robot_;
    bool dryrun_;
    std::ofstream torque_log_;
    std::unique_ptr<unitree::robot::g1::AudioClient> audio_;
    std::thread worker_;
    void writeClipping(const Sample& s) {
        static const char* policies[]={"hiking_stand","lsio","d435_student","crouch","lsio_unitree","d435_unitree","fsq_recover","fsq_stand2lie"};
        for(size_t i=0;i<29;++i) if(s.clip_mask & (uint32_t(1)<<i)) {
            int m=robot_.motor[i];
            double before=s.requested.q[i],after=s.sent.q[m]*robot_.sign[i];
            double kp=s.sent.kp[m],kd=s.sent.kd[m];
            double velocity=s.sent.dq[m]*robot_.sign[i],effort=s.sent.tau[m]*robot_.sign[i];
            double tau_before=kp*(before-s.q[i])-kd*s.dq[i],tau_after=kp*(after-s.q[i])-kd*s.dq[i];
            double low=robot_.position_low[i],high=robot_.position_high[i];
            torque_log_<<s.time_ns<<','<<s.command_index<<','<<policies[s.active]<<','
                <<(s.cold?"cold_start":(s.transition?"transition":"active"))<<','<<dryrun_<<','
                <<robot_.names[i]<<','<<i<<','<<m<<','<<s.q[i]<<','<<s.dq[i]<<','<<before<<','<<after<<','
                <<kp<<','<<kd<<','<<velocity<<','<<effort<<','<<tau_before<<','<<tau_after<<','
                <<tau_before+kd*velocity+effort<<','<<tau_after+kd*velocity+effort<<','<<s.tau_est[i]<<','
                <<s.requested.torque_limit[i]<<','<<low<<','<<high<<','<<(before<low||before>high)<<','<<(after<low||after>high)<<'\n';
        }
    }
    void loop() {
        std::vector<Sample> samples;double start=monotime();int old=-1;
        while(!quit_ || read_.load()!=write_.load()) {
            auto r=read_.load();auto w=write_.load();
            while(r!=w){
                const auto& s=queue_[r%queue_.size()];
                writeClipping(s);
                if(interval_!=-1)samples.push_back(s);
                ++r;
            }
            read_=r;
            torque_log_.flush();
            int mode=status.load();if(mode!=old){std::cout<<"Controller state: "<<mode<<" (0 stand, 1 lsio, 2 d435, 3 crouch, 4 lsio_unitree, 5 d435_unitree, 6 recover, 7 stand2lie; 8 returning to default; 9 transition; 10 waiting for START; 11 default-pose hold)"<<std::endl;old=mode;}
            int voice=voice_request.exchange(-1);
            if(audio_ && voice>=0) {
                try {
                    int ret=audio_->TtsMaker(voice==0?"已切换到盲走模式":"已切换到感知模式",0);
                    if(ret!=0)std::cerr<<"Mode voice failed: "<<ret<<std::endl;
                } catch(const std::exception& e) {std::cerr<<"Mode voice failed: "<<e.what()<<std::endl;}
            }
            if(!samples.empty()&&(quit_||monotime()-start>=interval_)) {
                for(int policy=0;policy<8;++policy) for(int transition=0;transition<=1;++transition) {
                    std::vector<double> times,infers,ages;
                    for(auto s:samples)if(s.active==policy && s.transition==bool(transition)){times.push_back(s.total);infers.push_back(s.infer);ages.push_back(s.frame_age);}
                    if(times.empty())continue;
                    std::sort(times.begin(),times.end());double mean=std::accumulate(times.begin(),times.end(),0.)/times.size();
                    size_t missed=std::count_if(times.begin(),times.end(),[this](double v){return v>deadline_;});
                    double rank=.95*(times.size()-1);size_t low=size_t(rank),high=std::min(low+1,times.size()-1);
                    std::cout<<"Latency policy="<<policy<<" "<<(transition?"transition":"steady")<<" n="<<times.size()<<" mean="<<mean<<" p95="<<times[low]+(times[high]-times[low])*(rank-low)<<" max="<<times.back()<<" ms missed="<<missed<<" inference_mean="<<std::accumulate(infers.begin(),infers.end(),0.)/infers.size()<<" depth_age_mean="<<std::accumulate(ages.begin(),ages.end(),0.)/ages.size()<<" ms"<<std::endl;
                }
                samples.clear();start=monotime();
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }
public:
    std::atomic<int> status{10};
    std::atomic<int> voice_request{-1};
    Reports(double interval,double deadline,const Robot& robot,bool dryrun,const fs::path& path,bool voice)
        :interval_(interval),deadline_(deadline),robot_(robot),dryrun_(dryrun),torque_log_(path) {
        require(torque_log_.is_open(),"Cannot open torque clipping log: "+path.string());
        torque_log_.precision(17);
        torque_log_<<"time_ns,command_index,policy,phase,dryrun,joint,node_index,motor_index,q_rad,dq_rad_s,target_before_rad,target_after_rad,kp,kd,dq_target_rad_s,tau_ff_nm,clip_tau_before_nm,clip_tau_after_nm,command_tau_before_nm,command_tau_after_nm,tau_est_nm,torque_limit_nm,joint_low_rad,joint_high_rad,target_before_outside_position_limits,target_after_outside_position_limits\n";
        torque_log_.flush();
        std::cout<<"Torque clipping CSV: "<<path<<"; dryrun="<<dryrun<<std::endl;
        if(voice){audio_=std::make_unique<unitree::robot::g1::AudioClient>();audio_->SetTimeout(1.0f);audio_->Init();}
        worker_=std::thread([this]{loop();});
    }
    ~Reports(){quit_=true;worker_.join();}
    void add(const Sample& s) {if(interval_==-1&&!s.clip_mask)return;auto w=write_.load();require(w-read_.load()<queue_.size(),"Report queue overflow");queue_[w%queue_.size()]=s;write_=w+1;}
};

struct Runtime {
    YAML::Node config;
    fs::path root;
    Robot robot;
    std::vector<std::unique_ptr<Policy>> policies;
    DepthProcessor processor;
    std::array<std::unique_ptr<FSQRecover>,2> fsq;
    static YAML::Node bundle(const fs::path& root,const YAML::Node& c) {return YAML::LoadFile((root/c["policies"]["d435_student"]["path"].as<std::string>()/"deploy.yaml").string());}
    static fs::path hardwarePath(const fs::path& root,const YAML::Node& c) {
        auto path=c["robot"]["hardware_deploy"];
        if(path)return root/path.as<std::string>();
        return root/c["policies"]["d435_student"]["path"].as<std::string>()/"deploy.yaml";
    }
    static YAML::Node depthConfig(const fs::path& root,const YAML::Node& c) {auto d=bundle(root,c)["camera"];for(auto kv:c["policies"]["d435_student"]["depth"])d[kv.first.as<std::string>()]=kv.second;return d;}
    Runtime(fs::path r,YAML::Node c):config(c),root(r),robot(c["robot"],YAML::LoadFile(hardwarePath(r,c).string())),processor(depthConfig(r,c)) {
        for(const auto& name:{"hiking_stand","lsio","d435_student","crouch","lsio_unitree","d435_unitree"}) {
            policies.push_back(std::make_unique<Policy>(name,c["policies"][name],c["camera"],root,robot));
            std::cout<<"Loaded TensorRT policy: "<<name<<std::endl;
        }
        for(size_t i=0;i<fsq.size();++i) {
            fsq[i]=std::make_unique<FSQRecover>(root/c[fsq_names[i]]["path"].as<std::string>(),robot,c["control_frequency_hz"].as<double>());
            std::cout<<"Loaded TensorRT policy: "<<fsq_names[i]<<std::endl;
        }
    }
    int index(const std::string& name) {for(size_t i=0;i<policies.size();++i)if(policies[i]->name==name)return i;throw std::runtime_error("Unknown policy: "+name);}
};

static size_t recordingBytes(const Policy& policy) {
    size_t bytes=sizeof(uint8_t)+sizeof(float);
    for(const Engine* engine:{policy.encoder.get(),policy.actor.get()})
        if(engine)for(const auto& binding:engine->bindings)bytes+=binding.size*sizeof(float);
    return bytes;
}
static void recordingMetadata(const Runtime& rt,const fs::path& directory,const fs::path& config_file,
                              bool real,const std::string& interface,double seconds,bool sequence) {
    fs::copy_file(config_file,directory/"config.yaml");
    fs::create_directory(directory/"models");
    YAML::Node meta;meta["format_version"]=2;meta["byte_order"]="little";
    meta["torque_order"]="node_order";
    meta["torque_units"]="Nm";
    fs::copy_file(Runtime::hardwarePath(rt.root,rt.config),directory/"hardware_deploy.yaml");
    meta["hardware_config_snapshot"]="hardware_deploy.yaml";
    meta["requested_tau"]="sent kp * (requested q - state q) + sent kd * (requested dq - state dq) + requested tau";
    meta["command_tau"]="sent kp * (sent q - state q) + sent kd * (sent dq - state dq) + sent tau; in node coordinates";
    meta["tau_est"]="LowState motor_state.tau_est sampled at control-cycle start; in node coordinates";
    meta["control_frequency_hz"]=rt.config["control_frequency_hz"].as<double>();
    meta["dryrun"]=!real;meta["interface"]=interface;
    meta["test_sequence"]=sequence;meta["seconds_limit"]=seconds;
    const std::vector<fs::path> sources={
        "run_d435_cpp.sh", "setup_g1_foxy.sh",
        "instinct_onboard/cpp/CMakeLists.txt",
        "instinct_onboard/cpp/main.cpp", "instinct_onboard/cpp/control.hpp",
        "instinct_onboard/cpp/engine.hpp", "instinct_onboard/cpp/recording.hpp",
        "instinct_onboard/cpp/crouch.hpp", "instinct_onboard/cpp/fsq_recover.hpp",
        "instinct_onboard/scripts/stream_depth_history.py",
        "instinct_onboard/instinct_onboard/ros_nodes/depth_history.py",
    };
    for(const auto& source:sources) {
        auto snapshot=fs::path("source")/source;
        fs::create_directories((directory/snapshot).parent_path());
        fs::copy_file(rt.root/source,directory/snapshot);
        meta["source_files"].push_back(snapshot.generic_string());
    }
    for(const auto& policy:rt.policies) {
        YAML::Node item;item["name"]=policy->name;
        auto relative=fs::path(policy->config["path"].as<std::string>())/
            (policy->hiking ? "params/env.yaml" : "deploy.yaml");
        auto policy_config=fs::path("policy_configs")/policy->name/relative.filename();
        fs::create_directories((directory/policy_config).parent_path());
        fs::copy_file(rt.root/relative,directory/policy_config);
        item["config_snapshot"]=policy_config.generic_string();
        for(const auto& pair:{std::pair<const char*,const Engine*>{"encoder",policy->encoder.get()},{"actor",policy->actor.get()}}) {
            if(!pair.second)continue;
            YAML::Node engine;engine["role"]=pair.first;engine["path"]=pair.second->path;
            auto snapshot=std::string("models/")+policy->name+"_"+pair.first+".engine";
            fs::copy_file(pair.second->path,directory/snapshot);
            engine["snapshot"]=snapshot;
            for(const auto& binding:pair.second->bindings) {
                YAML::Node b;b["name"]=binding.name;b["input"]=binding.input;b["shape"]=binding.shape;b["count"]=binding.size;
                engine["bindings"].push_back(b);
            }
            item["engines"].push_back(engine);
        }
        if(policy->depth) {
            bool height=false,velocity=false;
            for(const auto& b:policy->actor->bindings)if(!b.input){height|=b.name=="height_map";velocity|=b.name=="velocity";}
            auto model=policy->config["model_path"] ? policy->config["model_path"].as<std::string>() : std::string();
            auto engine=policy->config["engine_path"] ? policy->config["engine_path"].as<std::string>() : std::string();
            require(height==velocity,"D435 debug engine must expose both height_map and velocity");
            require((model.find("debug")==std::string::npos && engine.find("debug")==std::string::npos) || height,
                "Debug model path configured, but selected TensorRT engine has no debug outputs");
            if(height) {
                require(policy->actor->output("height_map").size==512 && policy->actor->output("velocity").size==3,
                    "Unexpected D435 debug output shapes");
            }
            item["debug_outputs"]=height;
        }
        meta["policies"].push_back(item);
    }
    for(size_t i=0;i<rt.fsq.size();++i) {
        const auto& name=fsq_names[i];const auto& actor=rt.fsq[i]->engine();
        auto bundle=rt.root/rt.config[name]["path"].as<std::string>();
        auto destination=fs::path("policy_configs")/name;
        fs::create_directories(directory/destination);
        fs::copy_file(bundle/"deploy.yaml",directory/destination/"deploy.yaml");
        auto motion=YAML::LoadFile((bundle/"deploy.yaml").string())["motion"].as<std::string>();
        fs::copy_file(bundle/motion,directory/destination/fs::path(motion).filename());
        YAML::Node item;item["name"]=name;item["config_snapshot"]=(destination/"deploy.yaml").generic_string();
        item["motion_snapshot"]=(destination/fs::path(motion).filename()).generic_string();
        YAML::Node engine;engine["role"]="actor";engine["path"]=actor.path;
        auto snapshot="models/"+name+"_actor.engine";
        fs::copy_file(actor.path,directory/snapshot);engine["snapshot"]=snapshot;
        for(const auto& binding:actor.bindings) {
            YAML::Node b;b["name"]=binding.name;b["input"]=binding.input;b["shape"]=binding.shape;b["count"]=binding.size;
            engine["bindings"].push_back(b);
        }
        item["engines"].push_back(engine);meta["policies"].push_back(item);
    }
    std::ofstream out(directory/"metadata.yaml");
    require(bool(out),"Cannot write recording metadata");
    out<<YAML::Dump(meta);
    out.close();require(bool(out),"Cannot finish recording metadata");
}
static void recordInference(std::vector<char>& row,uint8_t policy_index,const Policy& policy,float elapsed_ms,uint8_t& count) {
    pack(row,policy_index);pack(row,elapsed_ms);
    for(const Engine* engine:{policy.encoder.get(),policy.actor.get()})
        if(engine)for(const auto& binding:engine->bindings)packFloats(row,binding.data,binding.size);
    ++count;
}

template<class T> YAML::Node yamlArray(const T& data) {YAML::Node n;for(auto v:data)n.push_back(v);return n;}
static void replay(Runtime& rt,const std::string& file,const std::string& output) {
    auto fixture=YAML::LoadFile(file);YAML::Node results;
    DepthSnapshot ds;
    for(auto item:fixture["frames"]) {
        auto f=std::make_shared<DepthFrame>();f->id=item["id"].as<int>();
        int w=item["width"].as<int>(),h=item["height"].as<int>();auto data=item["metres"].as<std::vector<float>>();
        require(data.size()==size_t(w*h),"Fixture depth dimensions");rt.processor.process(cv::Mat(h,w,CV_32F,data.data()),*f);
        f->capture_ns=int64_t((walltime()-(fixture["frames"].size()-1-ds.count)/rt.config["camera"]["stream_fps"].as<double>())*1e9);
        ds.frames[ds.count++]=f;
    }
    for(auto step:fixture["steps"]) {
        State s;s.q=floats<29>(step["q"]);s.dq=floats<29>(step["dq"]);s.pelvis=floats<4>(step["pelvis"]);s.torso=floats<4>(step["torso"]);s.pelvis_gyro=floats<3>(step["pelvis_gyro"]);s.torso_gyro=floats<3>(step["torso_gyro"]);s.received=monotime();
        // Replay capture timestamps are rebased to now without changing frame spacing.
        double now=walltime();for(size_t i=0;i<ds.count;++i)const_cast<DepthFrame*>(ds.frames[i].get())->capture_ns=int64_t((now-(ds.count-1-i)/rt.config["camera"]["stream_fps"].as<double>())*1e9);
        int idx=rt.index(step["policy"].as<std::string>());auto& p=*rt.policies[idx];
        if(value(step,"reset",false))p.reset();
        Target nominal;nominal.q=floats<29>(step["nominal"]);
        auto cmd=floats<3>(step["command"]);bool exclusive=step["exclusive"].as<bool>();
        if(p.crouch)p.posture_command=floats<2>(step["posture_command"]);
        p.observe(s,cmd,&nominal,&nominal,exclusive,ds);
        auto t=p.infer(s,ds);if(exclusive)p.last_raw=p.raw;
        auto m=rt.robot.motorTarget(s,t);
        YAML::Node row;row["obs"]=yamlArray(p.obs);row["depth"]=yamlArray(p.depth_obs);row["raw"]=yamlArray(p.raw);row["target"]=yamlArray(t.q);row["kp"]=yamlArray(t.kp);row["kd"]=yamlArray(t.kd);row["torque_limit"]=yamlArray(t.torque_limit);row["motor"]=yamlArray(m.q);results.push_back(row);
    }
    YAML::Emitter out;out.SetFloatPrecision(9);out<<results;std::ofstream(output)<<out.c_str();
    std::cout<<"Replay complete: "<<results.size()<<" steps"<<std::endl;
}

static void run(Runtime& rt,bool real,const std::string& interface,double seconds,bool sequence,
                const fs::path& record_dir,const fs::path& config_file,bool voice) {
    require(!sequence||!real,"--test-sequence is dry-run only");
    const int fsq_offset=int(rt.policies.size());
    std::unique_ptr<Recorder> recorder;
    std::vector<char> row;
    if(!record_dir.empty()) {
        size_t maximum=512+3*29*sizeof(float);
        std::vector<size_t> sizes;for(const auto& p:rt.policies)sizes.push_back(recordingBytes(*p));
        for(const auto& p:rt.fsq) {
            size_t size=sizeof(uint8_t)+sizeof(float);
            for(const auto& b:p->engine().bindings)size+=b.size*sizeof(float);
            sizes.push_back(size);
        }
        std::sort(sizes.rbegin(),sizes.rend());maximum+=sizes[0]+sizes[1];
        recorder=std::make_unique<Recorder>(record_dir,maximum);
        row.resize(maximum);row.clear();
        recordingMetadata(rt,record_dir,config_file,real,interface,seconds,sequence);
        std::cout<<"Recording to "<<record_dir<<std::endl;
    }
    ChannelFactory::Instance()->Init(0,interface);
    if(real) {
        unitree::robot::b2::MotionSwitcherClient client;client.SetTimeout(5.f);client.Init();
        std::string form,name;require(client.CheckMode(form,name)==0,"MotionSwitcher CheckMode failed");
        if(!name.empty()){require(client.ReleaseMode()==0,"MotionSwitcher ReleaseMode failed");for(int i=0;i<5;++i){std::this_thread::sleep_for(std::chrono::milliseconds(500));require(client.CheckMode(form,name)==0,"MotionSwitcher CheckMode failed");if(name.empty())break;}}
        require(name.empty(),"Robot motion service is still active");
    }
    std::string command_topic=ddsTopic(rt.config["robot"]["low_cmd_topic"]);
    if(!real)command_topic+="_dryrun_cpp_"+std::to_string(getpid());
    ChannelPublisher<LowCmd_> publisher(command_topic);publisher.InitChannel();
    std::mutex state_mutex,publish_mutex;
    State state;std::atomic<bool> stop{false};std::string fault;
    auto off=[&](){std::lock_guard<std::mutex> lock(publish_mutex);stop=true;LowCmd_ cmd{};{std::lock_guard<std::mutex> guard(state_mutex);cmd.mode_machine()=state.mode_machine;}cmd.crc()=crc(cmd);publisher.Write(cmd);};
    ChannelSubscriber<LowState_> low(ddsTopic(rt.config["robot"]["low_state_topic"]));
    low.InitChannel([&](const void* data){
        const auto& m=*static_cast<const LowState_*>(data);State s;
        for(int i=0;i<29;++i){s.q[i]=m.motor_state()[rt.robot.motor[i]].q()*rt.robot.sign[i];s.dq[i]=m.motor_state()[rt.robot.motor[i]].dq()*rt.robot.sign[i];s.tau_est[i]=m.motor_state()[rt.robot.motor[i]].tau_est()*rt.robot.sign[i];}
        try {rt.robot.check(s);} catch(const std::exception& e){{std::lock_guard<std::mutex> guard(state_mutex);fault=e.what();}off();return;}
        std::lock_guard<std::mutex> guard(state_mutex);state.q=s.q;state.dq=s.dq;state.tau_est=s.tau_est;state.pelvis=m.imu_state().quaternion();state.pelvis_gyro=m.imu_state().gyroscope();state.received=monotime();state.mode_machine=m.mode_machine();
    },1);
    ChannelSubscriber<IMUState_> torso(ddsTopic(rt.config["robot"]["torso_imu_topic"]));
    torso.InitChannel([&](const void* data){const auto& m=*static_cast<const IMUState_*>(data);std::lock_guard<std::mutex> guard(state_mutex);state.torso=m.quaternion();state.torso_gyro=m.gyroscope();state.torso_received=monotime();},1);
    int estop_mask=0;for(auto b:rt.config["emergency_stop_buttons"])estop_mask|=button(b.as<std::string>());
    ChannelSubscriber<WirelessController_> joy(ddsTopic(rt.config["robot"]["joystick_topic"]));
    joy.InitChannel([&](const void* data){const auto& m=*static_cast<const WirelessController_*>(data);{std::lock_guard<std::mutex> guard(state_mutex);state.lx=m.lx();state.ly=m.ly();state.rx=m.rx();state.keys=m.keys();state.joy_received=monotime();}if(m.keys()&estop_mask)off();},1);
    float vln_timeout=value(rt.config["robot"],"vln_stick_timeout_s",.2f);
    require(vln_timeout>0,"VLN stick timeout must be positive");
    std::unique_ptr<ChannelSubscriber<WirelessController_>> vln_joy;
    if(rt.config["robot"]["vln_stick_topic"]){
        vln_joy=std::make_unique<ChannelSubscriber<WirelessController_>>(ddsTopic(rt.config["robot"]["vln_stick_topic"]));
        vln_joy->InitChannel([&](const void* data){const auto& m=*static_cast<const WirelessController_*>(data);std::lock_guard<std::mutex> guard(state_mutex);state.vln_lx=m.lx();state.vln_ly=m.ly();state.vln_rx=m.rx();state.vln_received=monotime();},1);
        std::cout<<"VLN stick "<<ddsTopic(rt.config["robot"]["vln_stick_topic"])<<" timeout "<<vln_timeout<<" s; wireless controller has priority"<<std::endl;
    }
    Camera camera(rt.processor,rt.config["camera"]["history_zmq_addr"].as<std::string>());
    double hz=rt.config["control_frequency_hz"].as<double>(),period=1/hz,interval=value(rt.config,"latency_report_interval_s",-1.);
    require(hz>0 && (interval==-1||interval>0),"Invalid timing config");
    auto log_dir=rt.root/".d435_validation";fs::create_directories(log_dir);
    auto log_id=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    Reports reports(interval,period*1000,rt.robot,!real,log_dir/("torque_clipping_cpp_"+std::to_string(log_id)+".csv"),voice);
    auto snapshot=[&](){std::lock_guard<std::mutex> guard(state_mutex);return state;};
    std::cout<<"Waiting for lowstate, torso IMU, joystick and depth; output="<<command_topic<<std::endl;
    double waiting_since=monotime();bool waiting_reported=false;
    while(!stop&&!interrupted){auto s=snapshot();auto ds=camera.snapshot();if(s.received&&s.torso_received&&(sequence||s.joy_received)&&ds.count)break;
        if(!waiting_reported && monotime()-waiting_since>5){std::cout<<"Buffers received: lowstate="<<bool(s.received)<<" torso="<<bool(s.torso_received)<<" joystick="<<bool(s.joy_received)<<" depth="<<ds.count<<std::endl;waiting_reported=true;}
        std::this_thread::sleep_for(std::chrono::milliseconds(20));}
    int active=rt.index(rt.config["initial_policy"].as<std::string>()),target=-1,transition_tick=0;
    int transition_ticks=std::max(1,int(std::round(rt.config["transition_duration_s"].as<double>()/period)));
    bool cold=true,has_last=false;Target last;
    enum class StartupPhase {Waiting,Returning,Holding};
    StartupPhase startup_phase=StartupPhase::Waiting;
    Target default_pose=rt.policies[active]->target(Joints{});
    default_pose.dq.fill(0);
    ::g1::DefaultPoseReturn startup_return;
    const int start_mask=button("start");
    if(!sequence)std::cout<<"Waiting for START with damping; START returns slowly to the default pose and holds it."<<std::endl;
    const int perception_index=rt.index("d435_student"),lsio_index=rt.index("lsio");
    const int unitree_perception_index=rt.index("d435_unitree"),unitree_lsio_index=rt.index("lsio_unitree");
    const int crouch_index=rt.index("crouch");
    auto& crouch=*rt.policies[crouch_index];
    CrouchPosture posture(crouch.config["posture"]["ramp_duration_s"].as<double>());
    int crouch_exit=-1,fsq_active=-1;
    uint16_t previous=0;
    std::vector<std::pair<int,int>> buttons;
    for(auto kv:rt.config["buttons"])buttons.emplace_back(button(kv.first.as<std::string>()),rt.index(kv.second.as<std::string>()));
    std::vector<std::pair<int,int>> fsq_buttons;
    for(size_t i=0;i<fsq_names.size();++i) {
        int mask=button(rt.config[fsq_names[i]]["button"].as<std::string>());
        require(!(mask&estop_mask),"FSQ button conflicts with emergency stop");
        fsq_buttons.emplace_back(mask,int(i));
    }
    require(fsq_buttons[0].first!=fsq_buttons[1].first,"FSQ buttons conflict");
    struct CommandRange {float forward,backward,lateral,yaw,linear_limit,yaw_limit;};
    std::vector<CommandRange> ranges(rt.policies.size());
    auto common_command=rt.config["command"];
    float deadband=common_command["deadband"].as<float>();
    Vec3 acceleration_limits{
        common_command["forward_accel_limit"].as<float>(),
        common_command["lateral_accel_limit"].as<float>(),
        common_command["yaw_accel_limit"].as<float>()};
    for(float limit:acceleration_limits)require(std::isfinite(limit)&&limit>0,"Command acceleration limits must be finite and positive");
    for(size_t i=0;i<rt.policies.size();++i){auto p=rt.policies[i]->config["command"];float linear=common_command["linear_scale"].as<float>();ranges[i]={value(p,"forward_scale",linear),value(p,"backward_scale",linear),value(p,"lateral_scale",common_command["lateral_scale"].as<float>()),value(p,"yaw_scale",common_command["yaw_scale"].as<float>()),value(p,"linear_speed_limit",0.f),value(p,"yaw_speed_limit",0.f)};}
    double start=monotime(),next=start;int sequence_stage=-1;
    Vec3 last_command{};
    double last_command_time=start;
    Sample sample;
    uint64_t command_index=0;
    uint64_t cycle_index=0;
    auto publish=[&](const State& s,const Target& t){
        auto m=rt.robot.motorTarget(s,t);LowCmd_ cmd{};cmd.mode_pr()=0;cmd.mode_machine()=s.mode_machine;
        for(int i=0;i<29;++i){auto& c=cmd.motor_cmd()[i];c.mode()=real?1:0;c.q()=m.q[i];c.dq()=m.dq[i];c.tau()=m.tau[i];c.kp()=m.kp[i];c.kd()=m.kd[i];}
        cmd.crc()=crc(cmd);std::lock_guard<std::mutex> lock(publish_mutex);if(stop||interrupted)return;require(publisher.Write(cmd),"DDS command publication failed");
        sample.time_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
        sample.command_index=++command_index;
        sample.active=fsq_active<0?active:fsq_offset+fsq_active;sample.cold=cold;
        sample.q=s.q;sample.dq=s.dq;sample.tau_est=s.tau_est;sample.requested=t;sample.sent=m;
        if(rt.robot.clip)for(size_t i=0;i<29;++i)
            if(t.q[i]!=m.q[rt.robot.motor[i]]*rt.robot.sign[i])sample.clip_mask|=uint32_t(1)<<i;
    };
    try {
        while(!stop&&!interrupted&&(seconds<=0||monotime()-start<seconds)) {
            sample=Sample{};
            double began=monotime();
            int64_t began_wall_ns=recorder ? std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count() : 0;
            auto s=snapshot();auto ds=camera.snapshot();
            require(began-s.received<=.1 && began-s.torso_received<=.1,"Robot state/IMU stale");
            rt.robot.check(s);
            bool transitioning=target>=0;double inference_ms=0;
            int previous_policy=(cold||fsq_active>=0)?-1:active;
            bool depth_fallback=false;
            if(fsq_active<0 && !cold)for(int index:{target,active}) {
                if(index<0 || !rt.policies[index]->depth)continue;
                const auto& perception=*rt.policies[index];
                double depth_age=perception.depthAge(ds);
                if(depth_age<=perception.depth_max_age)continue;
                active=index==unitree_perception_index?unitree_lsio_index:lsio_index;
                std::cout<<"Switching to "<<rt.policies[active]->name<<": latest depth frame age "<<depth_age*1000
                    <<" ms exceeds "<<perception.depth_max_age*1000<<" ms"<<std::endl;
                target=-1;transition_tick=0;depth_fallback=true;
                break;
            }
            auto request=[&](int requested){
                if((cold&&startup_phase!=StartupPhase::Holding)||depth_fallback||target>=0||(!cold&&fsq_active<0&&requested==active))return;
                const auto& requested_policy=*rt.policies[requested];
                double depth_age=requested_policy.depthAge(ds);
                if(requested_policy.depth && depth_age>requested_policy.depth_max_age) {
                    std::cout<<"Rejected "<<requested_policy.name<<": latest depth frame age "<<depth_age*1000
                        <<" ms exceeds "<<requested_policy.depth_max_age*1000<<" ms"<<std::endl;
                    return;
                }
                if(!rt.policies[requested]->ready(s,ds))return;
                if(cold) {
                    auto& p=*rt.policies[requested];
                    for(int i=0;i<29;++i)p.last_raw[i]=(last.q[p.node_index[i]]*p.signs[i]-p.defaults[i])/p.scale[i];
                    active=requested;cold=false;last_command.fill(0);return;
                }
                if(fsq_active>=0) {
                    for(auto& p:rt.policies)p->reset();
                    fsq_active=-1;active=requested;target=-1;transition_tick=0;return;
                }
                if(active==crouch_index && !posture.upright()) {crouch_exit=requested;return;}
                if(rt.policies[active]->hiking && rt.policies[requested]->hiking){rt.policies[requested]->reset();active=requested;}
                else{target=requested;transition_tick=0;}
            };
            if(sequence) {
                cold=false;
                // Populate all histories before the first synthetic button press.
                int stage=int((began-start)/6);
                if(stage!=sequence_stage && stage>0){static const int order[]={0,1,2,3,4,5,0};request(order[stage%7]);if(active==order[stage%7]||target==order[stage%7])sequence_stage=stage;}
            }
            int fsq_requested=policyRequest(s.keys,previous,fsq_buttons,bool(s.keys&estop_mask));
            if(fsq_requested>=0) {
                Target held;if(has_last)held=last;else {held.q=s.q;held.kd.fill(2);}
                rt.fsq[fsq_requested]->reset(held);
                fsq_active=fsq_requested;cold=false;target=-1;transition_tick=0;crouch_exit=-1;
                posture.reset();crouch.posture_command.fill(0);last_command.fill(0);
                std::cout<<"Entering "<<fsq_names[fsq_active]<<std::endl;
            }
            if(cold && startup_phase==StartupPhase::Waiting && (s.keys&start_mask) && !(previous&start_mask)
                    && !buttonHeld(s.keys,fsq_buttons) && !(s.keys&estop_mask)) {
                const double startup_duration=startup_return.begin(s.q,default_pose.q,began);
                startup_phase=StartupPhase::Returning;
                std::cout<<"Returning to default pose over "<<startup_duration<<" seconds; then holding until a policy button."<<std::endl;
            }
            int requested=policyRequest(s.keys,previous,buttons,buttonHeld(s.keys,fsq_buttons)||bool(s.keys&estop_mask));
            if(requested>=0)request(requested);
            if(fsq_active<0 && !cold && active==crouch_index && target<0) {
                crouch.posture_command=posture.step(crouch_exit<0,period);
                if(crouch_exit>=0 && posture.upright()) {int requested=crouch_exit;crouch_exit=-1;request(requested);}
            } else {posture.reset();crouch.posture_command.fill(0);}
            previous=s.keys;Vec3 command{};
            if(fsq_active<0 && !cold && target<0 && crouch_exit<0 && !sequence){
                const auto& range=ranges[active];float db=deadband;
                auto axis=[db](float v,float scale){return std::abs(v)<=db?0.f:std::copysign((std::abs(v)-db)/(1-db)*scale,v);};
                bool remote_stick=std::abs(s.lx)>db||std::abs(s.ly)>db||std::abs(s.rx)>db;
                bool vln_live=s.vln_received>0&&began-s.vln_received<=vln_timeout;
                if(!remote_stick&&s.keys==0&&vln_live) {
                    // Bridge encodes physical m/s with its own 1.2/1.2/1.57 full scale; decode with the
                    // same constants, then bound every axis by this slot's manual limit.
                    command={axis(s.vln_ly,1.2f),axis(-s.vln_lx,1.2f),axis(-s.vln_rx,1.57f)};
                    command[0]=std::clamp(command[0],-range.backward,range.forward);
                    command[1]=std::clamp(command[1],-range.lateral,range.lateral);
                    command[2]=std::clamp(command[2],-range.yaw,range.yaw);
                } else {
                    command={axis(s.ly,s.ly>=0?range.forward:range.backward),
                             axis(-s.lx,range.lateral),axis(-s.rx,range.yaw)};
                }
                float planar=std::hypot(command[0],command[1]);
                if(range.linear_limit>0&&planar>range.linear_limit){float scale=range.linear_limit/planar;command[0]*=scale;command[1]*=scale;}
                if(range.yaw_limit>0)command[2]=std::clamp(command[2],-range.yaw_limit,range.yaw_limit);
            }
            double command_dt=began-last_command_time;
            for(size_t i=0;i<command.size();++i) {
                float step=acceleration_limits[i]*command_dt;
                command[i]=last_command[i]+std::clamp(command[i]-last_command[i],-step,step);
            }
            last_command=command;last_command_time=began;
            if(active==crouch_index)command=limitPostureVelocity(command,crouch.posture_command[0],
                crouch.config["posture"]["low_speed_limit"].as<float>(),crouch.config["posture"]["low_yaw_limit"].as<float>());
            uint8_t inference_count=0;size_t inference_count_offset=0;float blend_weight=0;
            if(recorder) {
                row.clear();pack(row,++cycle_index);
                pack(row,began_wall_ns);pack(row,began);
                float state_age_ms=float((began-s.received)*1000);pack(row,state_age_ms);
                uint64_t depth_id=ds.latest()?ds.latest()->id:0;int64_t depth_ns=ds.latest()?ds.latest()->capture_ns:0;
                pack(row,depth_id);pack(row,depth_ns);
                pack(row,uint8_t(fsq_active<0?active:fsq_offset+fsq_active));pack(row,uint8_t(target<0?255:target));pack(row,uint8_t(cold?0:(target>=0?2:1)));
                packFloats(row,command.data(),command.size());
                inference_count_offset=row.size();pack(row,inference_count);
            }
            if(fsq_active>=0) {
                transitioning=false;
                auto& fsq=*rt.fsq[fsq_active];bool infer=fsq.step>=2;
                double began_infer=monotime();auto t=fsq.run(s);inference_ms=(monotime()-began_infer)*1000;
                if(recorder&&infer) {
                    pack(row,uint8_t(fsq_offset+fsq_active));pack(row,float(inference_ms));
                    for(const auto& b:fsq.engine().bindings)packFloats(row,b.data,b.size);
                    ++inference_count;
                }
                publish(s,t);last=t;has_last=true;
                for(auto& p:rt.policies)p->observe(s,command,&last,&last,false,ds);
            } else if(cold){
                Target t=default_pose;
                if(startup_phase==StartupPhase::Waiting) {t.q=s.q;t.kp.fill(0);t.kd.fill(2);}
                else if(startup_phase==StartupPhase::Returning) {
                    if(startup_return.sample(began,t.q)) {
                        startup_phase=StartupPhase::Holding;
                        std::cout<<"Default-pose position/damping hold; select R1/X/Y/B/A/down to run a policy."<<std::endl;
                    }
                }
                publish(s,t);last=t;has_last=true;
                for(auto& p:rt.policies)p->observe(s,command,&last,&last,false,ds);
            } else {
                transitioning=target>=0;double infer_start;
                auto& p=*rt.policies[active];Target t;
                if(p.hiking && target<0){
                    p.observe(s,command,has_last?&last:nullptr,has_last?&last:nullptr,true,ds);
                    infer_start=monotime();t=p.infer(s,ds);inference_ms=(monotime()-infer_start)*1000;
                    if(recorder)recordInference(row,uint8_t(active),p,float(inference_ms),inference_count);
                    publish(s,t);
                    // Hiking standby histories observe the just-published nominal command.
                    last=t;has_last=true;for(size_t i=0;i<rt.policies.size();++i)if(int(i)!=active)rt.policies[i]->observe(s,command,&last,&last,false,ds);
                } else {
                    for(size_t i=0;i<rt.policies.size();++i)rt.policies[i]->observe(s,command,has_last?&last:nullptr,has_last?&last:nullptr,target<0&&int(i)==active&&!depth_fallback,ds);
                    infer_start=monotime();t=p.infer(s,ds);
                    double first_done=monotime();
                    if(recorder)recordInference(row,uint8_t(active),p,float((first_done-infer_start)*1000),inference_count);
                    if(target>=0){auto& other=*rt.policies[target];auto other_start=monotime();auto b=other.infer(s,ds);
                        if(recorder)recordInference(row,uint8_t(target),other,float((monotime()-other_start)*1000),inference_count);
                        float phase=float(++transition_tick)/transition_ticks;float w=phase*phase*(3-2*phase);blend_weight=w;t=blend(t,b,w);if(transition_tick>=transition_ticks){other.last_raw=other.raw;active=target;target=-1;}}
                    else p.last_raw=p.raw;
                    inference_ms=(monotime()-infer_start)*1000;publish(s,t);last=t;has_last=true;
                }
            }
            reports.status=cold?(startup_phase==StartupPhase::Waiting?10:(startup_phase==StartupPhase::Holding?11:8)):(fsq_active>=0?fsq_offset+fsq_active:(target>=0?9:active));
            if(voice && !cold && fsq_active<0 && target<0 && (active!=previous_policy||depth_fallback)) {
                if(active==lsio_index||active==unitree_lsio_index)reports.voice_request=0;
                else if(active==perception_index||active==unitree_perception_index)reports.voice_request=1;
            }
            double age=ds.latest()?(walltime()-ds.latest()->capture_ns*1e-9)*1000:0;
            sample.infer=inference_ms;sample.frame_age=age;sample.transition=transitioning;
            if(recorder) {
                row[inference_count_offset]=char(inference_count);
                size_t total_offset=row.size();pack(row,0.f);
                pack(row,float(sample.infer));pack(row,float(sample.frame_age));pack(row,blend_weight);
                pack(row,sample.time_ns);pack(row,sample.command_index);
                packFloats(row,sample.requested.q.data(),sample.requested.q.size());
                packFloats(row,sample.sent.q.data(),sample.sent.q.size());
                Joints requested_tau{},command_tau{};
                for(size_t i=0;i<29;++i) {
                    int m=rt.robot.motor[i];float sign=rt.robot.sign[i];
                    requested_tau[i]=sample.sent.kp[m]*(sample.requested.q[i]-sample.q[i])
                        +sample.sent.kd[m]*(sample.requested.dq[i]-sample.dq[i])+sample.requested.tau[i];
                    command_tau[i]=sample.sent.kp[m]*(sample.sent.q[m]*sign-sample.q[i])
                        +sample.sent.kd[m]*(sample.sent.dq[m]*sign-sample.dq[i])+sample.sent.tau[m]*sign;
                }
                packFloats(row,requested_tau.data(),requested_tau.size());
                packFloats(row,command_tau.data(),command_tau.size());
                packFloats(row,sample.tau_est.data(),sample.tau_est.size());
                float total_ms=float((monotime()-began)*1000);
                std::memcpy(row.data()+total_offset,&total_ms,sizeof(total_ms));
                recorder->add(row);
            }
            sample.total=(monotime()-began)*1000;
            reports.add(sample);
            next+=period;if(next<monotime())next+=std::ceil((monotime()-next)/period)*period;
            std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(next))));
        }
        {std::lock_guard<std::mutex> guard(state_mutex);if(!fault.empty())throw std::runtime_error(fault);}
    } catch(...) {off();recorder.reset();throw;}
    off();
    recorder.reset();
    std::cout<<"Stopped; motor mode-off command published to "<<command_topic<<std::endl;
}

int main(int argc,char** argv) {
    try {
        fs::path root=fs::current_path(),config,record_dir;std::string interface="eth0",fixture,output;bool real=false,sequence=false,record=false,voice=true;double seconds=0;
        for(int i=1;i<argc;++i){std::string arg=argv[i];auto next=[&](){require(i+1<argc,"Missing value for "+arg);return std::string(argv[++i]);};
            if(arg=="--root")root=next();else if(arg=="--config")config=next();else if(arg=="--interface")interface=next();else if(arg=="--seconds")seconds=std::stod(next());else if(arg=="--nodryrun")real=true;else if(arg=="--test-sequence")sequence=true;else if(arg=="--replay")fixture=next();else if(arg=="--output")output=next();else if(arg=="--record")record=true;else if(arg=="--no-voice")voice=false;else throw std::runtime_error("Unknown argument: "+arg);
        }
        require(!(real&&!fixture.empty()),"Replay cannot send motor commands");
        require(fixture.empty()||!record,"Replay cannot record a live control loop");
        if(config.empty())config=root/"instinct_onboard/configs/g1_four_policies.yaml";
        if(record) {
            auto now=std::chrono::system_clock::now();
            auto micros=std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count();
            std::time_t seconds_now=std::chrono::system_clock::to_time_t(now);
            std::tm local{};localtime_r(&seconds_now,&local);
            std::ostringstream name;name<<std::put_time(&local,"%Y%m%d_%H%M%S")<<'_'<<std::setw(6)<<std::setfill('0')<<micros%1000000;
            record_dir=root/"recordings"/name.str();
        }
        std::signal(SIGINT,signalHandler);std::signal(SIGTERM,signalHandler);
        cv::setNumThreads(1);
        Runtime runtime(root,resolvePolicyConfig(YAML::LoadFile(config.string())));
        if(!fixture.empty()){require(!output.empty(),"Replay requires --output");replay(runtime,fixture,output);}
        else run(runtime,real,interface,seconds,sequence,record_dir,config,voice);
        return 0;
    }catch(const std::exception& e){std::cerr<<"FAULT: "<<e.what()<<std::endl;return 1;}
}
