// Compare a planner TensorRT engine with the unchanged planner_sonic.onnx on CPU ONNX Runtime and write the proof
// file that SonicPlanner/trtSession require (<engine>.json). Same case set as OnboardMimic's JP5 validation:
// modes idle / slow walk / squat x seeds {0, 42, 1234, 65535} x {standing context, perturbed joints + 0.3 rad facing}.
//
//   planner_engine_check --onnx planner_sonic.onnx --engine planner_sonic_fp32.plan [--transformed planner_sonic_trt.onnx]
//
// Writes <engine>.json with passed=true only if every case matches (atol = rtol = 1e-3, frame count exact).
#include "robomimic/runtime.h"
#include <fstream>
#include <iostream>
#include <random>

using namespace rm;
namespace {
void setFloat(Session& s,const std::string& name,const std::vector<float>& v) {
    auto& t=s.inputs.at(name).f;require(t.size()==v.size(),"Planner input size: "+name);std::copy(v.begin(),v.end(),t.begin());
}
void setInt(Session& s,const std::string& name,const std::vector<int64_t>& v) {
    auto& t=s.inputs.at(name).i;require(t.size()==v.size(),"Planner integer input size: "+name);std::copy(v.begin(),v.end(),t.begin());
}
}
int main(int argc,char** argv) {
    try {
        std::string onnx,engine,transformed;
        for(int k=1;k<argc;++k) {
            std::string a=argv[k];auto value=[&]{require(k+1<argc,"Missing value for "+a);return std::string(argv[++k]);};
            if(a=="--onnx")onnx=value();else if(a=="--engine")engine=value();else if(a=="--transformed")transformed=value();
            else throw std::runtime_error("Unknown argument: "+a);
        }
        require(!onnx.empty() && !engine.empty(),"--onnx and --engine are required");
        const std::string engineSha=sha256(engine);
        auto cpu=onnxSession(onnx,2);
        auto gpu=nativeTrtSession(engine,engineSha,false);
        for(const auto& [name,t]:cpu->inputs) {
            require(gpu->inputs.count(name),"Engine misses input "+name);
            require(gpu->inputs.at(name).count()==t.count(),"Engine input size "+name);
        }
        for(const char* name:{"mujoco_qpos","num_pred_frames"})require(gpu->outputs.count(name),std::string("Engine misses output ")+name);

        std::vector<float> stand(29,0.f);
        for(int side:{0,6}){stand[side]=-.312f;stand[side+3]=.669f;stand[side+4]=-.363f;}
        stand[15]=stand[22]=.2f;stand[16]=.2f;stand[23]=-.2f;stand[18]=stand[25]=.6f;
        Json cases=Json::array();bool passed=true;double gpuMax=0,gpuSum=0;int count=0;
        for(int mode:{0,1,4})for(int64_t seed:{0,42,1234,65535})for(bool perturb:{false,true}) {
            std::vector<float> context(4*36,0.f);std::mt19937 rng(static_cast<unsigned>(seed));
            std::uniform_real_distribution<float> noise(-.01f,.01f);
            for(int n=0;n<4;++n){float* x=context.data()+n*36;x[2]=.78874f;x[3]=1;for(int k=0;k<29;++k)x[7+k]=stand[k]+(perturb?noise(rng):0.f);}
            const float facing=perturb?.3f:0.f;
            for(Session* s:{cpu.get(),gpu.get()}) {
                setFloat(*s,"context_mujoco_qpos",context);
                setInt(*s,"mode",{mode});setInt(*s,"random_seed",{seed});setInt(*s,"has_specific_target",{0});
                setInt(*s,"allowed_pred_num_tokens",{1,1,1,1,1,1,0,0,0,0,0});
                setFloat(*s,"target_vel",{mode==1?.4f:-1.f});setFloat(*s,"height",{mode==4?.75f:-1.f});
                setFloat(*s,"movement_direction",{1,0,0});setFloat(*s,"facing_direction",{std::cos(facing),std::sin(facing),0});
                setFloat(*s,"specific_target_positions",std::vector<float>(12,0.f));setFloat(*s,"specific_target_headings",std::vector<float>(4,0.f));
            }
            cpu->run();
            const double start=now();gpu->run();const double ms=(now()-start)*1000;
            gpuMax=std::max(gpuMax,ms);gpuSum+=ms;++count;
            const auto& a=cpu->outputs.at("mujoco_qpos").f;const auto& b=gpu->outputs.at("mujoco_qpos").f;
            const int64_t framesCpu=cpu->outputs.at("num_pred_frames").i.at(0),framesGpu=gpu->outputs.at("num_pred_frames").i.at(0);
            // Only the predicted frames carry meaning; the tail of the fixed 64-frame buffer is padding.
            double maxErr=0;bool ok=framesCpu==framesGpu && framesCpu>=2 && framesCpu<=64;
            for(int64_t k=0;ok && k<framesCpu*36;++k) {
                double e=std::abs(double(a[k])-b[k]);maxErr=std::max(maxErr,e);
                if(e>1e-3+1e-3*std::abs(double(a[k])))ok=false;
            }
            passed=passed && ok;
            cases.push_back({{"mode",mode},{"seed",seed},{"perturbed",perturb},{"frames_onnx",framesCpu},{"frames_engine",framesGpu},
                             {"max_abs_error",maxErr},{"match",ok},{"engine_ms",ms}});
        }
        for(int k=0;k<20;++k){const double start=now();gpu->run();const double ms=(now()-start)*1000;gpuMax=std::max(gpuMax,ms);gpuSum+=ms;++count;}
        Json proof={{"passed",passed},{"precision","fp32_no_tf32"},{"source_sha256",sha256(onnx)},{"engine_sha256",engineSha},
                    {"source",onnx},{"engine",engine},{"engine_ms_mean",gpuSum/count},{"engine_ms_max",gpuMax},{"cases",cases},
                    {"scope","24 synthetic planner cases, TensorRT vs CPU ONNX Runtime on the original model; not closed-loop or physical validation"}};
        if(!transformed.empty())proof["transformed_onnx_sha256"]=sha256(transformed);
        std::ofstream(engine+".json")<<proof.dump(2)<<'\n';
        std::cout<<proof.dump(2)<<std::endl;
        return passed?0:1;
    } catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
