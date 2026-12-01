#include "robomimic/runtime.h"
#ifdef RM_TENSORRT
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <fstream>
#include <iostream>
#include <cstring>

namespace rm {
namespace {
void cuda(cudaError_t result) { require(result==cudaSuccess,std::string("CUDA: ")+cudaGetErrorString(result)); }
class Logger : public nvinfer1::ILogger {
    void log(Severity severity,const char* message) noexcept override {
        if(severity<=Severity::kWARNING)std::cerr<<"[TensorRT] "<<message<<'\n';
    }
};
class Trt final:public Session {
    Logger logger_;
    std::unique_ptr<nvinfer1::IRuntime> runtime_;
    std::unique_ptr<nvinfer1::ICudaEngine> engine_;
    std::unique_ptr<nvinfer1::IExecutionContext> context_;
    struct Buffer { void* device=nullptr;void* host=nullptr;size_t bytes=0;Tensor* tensor=nullptr;bool input=false; };
    std::vector<Buffer> buffers_;
    std::vector<void*> bindings_;
    cudaStream_t stream_=nullptr;
    cudaGraph_t graph_=nullptr;
    cudaGraphExec_t executable_=nullptr;
    bool useGraph_=false;
    void cleanup() noexcept {
        if(stream_)cudaStreamSynchronize(stream_);
        if(executable_)cudaGraphExecDestroy(executable_);
        if(graph_)cudaGraphDestroy(graph_);
        for(auto& b:buffers_) {if(b.device)cudaFree(b.device);if(b.host)cudaFreeHost(b.host);}
        if(stream_)cudaStreamDestroy(stream_);
    }
public:
    Trt(const std::string& path,bool graph):useGraph_(graph) {
        try {
            int devices=0;cuda(cudaGetDeviceCount(&devices));require(devices>0,"No CUDA device");
            runtime_.reset(nvinfer1::createInferRuntime(logger_));require(bool(runtime_),"TensorRT runtime failed");
            std::ifstream file(path,std::ios::binary);std::vector<char> bytes((std::istreambuf_iterator<char>(file)),{});
            engine_.reset(runtime_->deserializeCudaEngine(bytes.data(),bytes.size()));require(bool(engine_),"Cannot deserialize engine");
            context_.reset(engine_->createExecutionContext());require(bool(context_),"Cannot create TensorRT context");
            cuda(cudaStreamCreateWithFlags(&stream_,cudaStreamNonBlocking));
            int count=engine_->getNbBindings();buffers_.resize(count);bindings_.resize(count);
            for(int k=0;k<count;++k) {
                auto& b=buffers_[k];b.input=engine_->bindingIsInput(k);
                auto& t=(b.input?inputs:outputs)[engine_->getBindingName(k)];b.tensor=&t;
                auto d=engine_->getBindingDimensions(k);size_t n=1;
                for(int j=0;j<d.nbDims;++j){require(d.d[j]>0,"Dynamic TensorRT binding unsupported");t.shape.push_back(d.d[j]);n*=d.d[j];}
                auto type=engine_->getBindingDataType(k);
                require(type==nvinfer1::DataType::kFLOAT || type==nvinfer1::DataType::kINT32,"TensorRT binding must be fp32/int32");
                if(type==nvinfer1::DataType::kFLOAT)t.f.resize(n);else t.i.resize(n);
                b.bytes=n*4;cuda(cudaMalloc(&b.device,b.bytes));cuda(cudaMallocHost(&b.host,b.bytes));std::memset(b.host,0,b.bytes);bindings_[k]=b.device;
            }
        } catch(...) {cleanup();throw;}
    }
    ~Trt() override {cleanup();}
    void run() override {
        for(auto& b:buffers_)if(b.input) {
            if(!b.tensor->f.empty())std::memcpy(b.host,b.tensor->f.data(),b.bytes);
            else for(size_t k=0;k<b.tensor->i.size();++k) {
                auto v=b.tensor->i[k];require(v>=INT32_MIN && v<=INT32_MAX,"Integer input overflow");static_cast<int32_t*>(b.host)[k]=v;
            }
            cuda(cudaMemcpyAsync(b.device,b.host,b.bytes,cudaMemcpyHostToDevice,stream_));
        }
        if(useGraph_ && !executable_) {
            require(context_->enqueueV2(bindings_.data(),stream_,nullptr),"TensorRT warmup failed");cuda(cudaStreamSynchronize(stream_));
            cuda(cudaStreamBeginCapture(stream_,cudaStreamCaptureModeThreadLocal));
            bool ok=context_->enqueueV2(bindings_.data(),stream_,nullptr);
            auto status=cudaStreamEndCapture(stream_,&graph_);cuda(status);require(ok,"TensorRT graph capture failed");
            cuda(cudaGraphInstantiate(&executable_,graph_,nullptr,nullptr,0));
        }
        if(executable_)cuda(cudaGraphLaunch(executable_,stream_));
        else require(context_->enqueueV2(bindings_.data(),stream_,nullptr),"TensorRT inference failed");
        for(auto& b:buffers_)if(!b.input)cuda(cudaMemcpyAsync(b.host,b.device,b.bytes,cudaMemcpyDeviceToHost,stream_));
        cuda(cudaStreamSynchronize(stream_));
        for(auto& b:buffers_)if(!b.input) {
            if(b.tensor->f.empty()) {  // int32 output (e.g. the planner's num_pred_frames)
                const auto* v=static_cast<const int32_t*>(b.host);
                for(size_t k=0;k<b.tensor->i.size();++k)b.tensor->i[k]=v[k];
                continue;
            }
            std::memcpy(b.tensor->f.data(),b.host,b.bytes);
            for(float v:b.tensor->f)require(std::isfinite(v),"Non-finite TensorRT output");
        }
    }
};
}
std::unique_ptr<Session> nativeTrtSession(const std::string& path,const std::string& digest,bool graph) {
    require(sha256(path)==digest,"Native TensorRT engine digest mismatch: "+path);
    return std::make_unique<Trt>(path,graph);
}
std::unique_ptr<Session> trtSession(const std::string& path,const std::string& sourceSha,bool graph) {
    auto proof=readJson(path+".json");
    require(proof.at("passed")==true && proof.at("precision")=="fp32_no_tf32" &&
            proof.at("engine_sha256")==sha256(path) && proof.at("source_sha256")==sourceSha,
            "TensorRT engine/source validation mismatch: "+path);
    return std::make_unique<Trt>(path,graph);
}
std::unique_ptr<Session> trtSession(const Json& cfg,bool graph) {
    return trtSession(cfg.at("engine").get<std::string>(),cfg.at("model_sha256").get<std::string>(),graph);
}
}
#else
namespace rm { std::unique_ptr<Session> trtSession(const Json&,bool) {throw std::runtime_error("Build with RM_TENSORRT=ON");} }
namespace rm { std::unique_ptr<Session> trtSession(const std::string&,const std::string&,bool) {throw std::runtime_error("Build with RM_TENSORRT=ON");} }
namespace rm { std::unique_ptr<Session> nativeTrtSession(const std::string&,const std::string&,bool) {throw std::runtime_error("Build with RM_TENSORRT=ON");} }
#endif
