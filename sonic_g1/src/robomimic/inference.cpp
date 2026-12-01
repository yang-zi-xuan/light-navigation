#include "robomimic/runtime.h"
#include <onnxruntime_cxx_api.h>
#include <openssl/sha.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <list>
#include <sstream>

namespace rm {
double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
void require(bool condition, const std::string& message) { if (!condition) throw std::runtime_error(message); }
Json readJson(const std::string& path) {
    std::ifstream file(path); require(bool(file), "Cannot open " + path); return Json::parse(file);
}
Json readAssetConfig(const std::string& path, std::initializer_list<const char*> assets) {
    Json config = readJson(path);
    const auto base = std::filesystem::absolute(path).parent_path();
    for (const char* key : assets) {
        if (config.contains(key))
            config[key] = (base / config.at(key).get<std::string>()).lexically_normal().string();
    }
    return config;
}
std::string sha256(const std::string& path) {
    std::ifstream file(path, std::ios::binary); require(bool(file), "Cannot open " + path);
    SHA256_CTX context; SHA256_Init(&context);
    std::array<char, 65536> buffer;
    while (file) { file.read(buffer.data(), buffer.size()); SHA256_Update(&context, buffer.data(), file.gcount()); }
    unsigned char hash[SHA256_DIGEST_LENGTH]; SHA256_Final(hash, &context);
    std::ostringstream out; out << std::hex << std::setfill('0');
    for (auto b : hash) out << std::setw(2) << unsigned(b);
    return out.str();
}
class Onnx final : public Session {
    Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "sonic_planner"};
    Ort::SessionOptions options_;
    std::unique_ptr<Ort::Session> session_;
    Ort::MemoryInfo memory_ = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::vector<std::string> inputNames_, outputNames_;
    std::vector<const char*> inputPtrs_, outputPtrs_;
    std::vector<Ort::Value> in_, out_;
    // int32 tensors (e.g. the planner's num_pred_frames) live here and are mirrored into Tensor::i.
    std::list<std::pair<Tensor*,std::vector<int32_t>>> int32_;
    void bind(bool input) {
        auto& tensors = input ? inputs : outputs;
        auto& names = input ? inputNames_ : outputNames_;
        auto& pointers = input ? inputPtrs_ : outputPtrs_;
        auto& values = input ? in_ : out_;
        Ort::AllocatorWithDefaultOptions allocator;
        size_t count = input ? session_->GetInputCount() : session_->GetOutputCount();
        for (size_t k=0; k<count; ++k) {
            auto name = input ? session_->GetInputNameAllocated(k,allocator) : session_->GetOutputNameAllocated(k,allocator);
            auto type = input ? session_->GetInputTypeInfo(k) : session_->GetOutputTypeInfo(k);
            auto info = type.GetTensorTypeAndShapeInfo();
            auto shape = info.GetShape();
            size_t elements=1;
            for (auto& n : shape) {
                if(n<0) n=1; // Symbolic batch is the deployment batch of 1.
                require(n>0 && n<1000000, "Expected static tensor " + std::string(name.get()));
                elements*=n;
            }
            require(elements<10000000, "Tensor too large");
            auto& t = tensors[name.get()]; t.shape=shape;
            if (info.GetElementType()==ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
                t.f.resize(elements);
                values.push_back(Ort::Value::CreateTensor<float>(memory_,t.f.data(),elements,shape.data(),shape.size()));
            } else if (info.GetElementType()==ONNX_TENSOR_ELEMENT_DATA_TYPE_INT32) {
                t.i.resize(elements);
                auto& [owner,buffer]=int32_.emplace_back(&t,std::vector<int32_t>(elements));
                values.push_back(Ort::Value::CreateTensor<int32_t>(memory_,buffer.data(),elements,shape.data(),shape.size()));
                (void)owner;
            } else {
                require(info.GetElementType()==ONNX_TENSOR_ELEMENT_DATA_TYPE_INT64, "Unsupported tensor type");
                t.i.resize(elements);
                values.push_back(Ort::Value::CreateTensor<int64_t>(memory_,t.i.data(),elements,shape.data(),shape.size()));
            }
            names.emplace_back(name.get());
        }
        for (auto& name : names) pointers.push_back(name.c_str());
    }
public:
    Onnx(const std::string& path, int threads) {
        require(threads>=1 && threads<=32,"Invalid ONNX thread count");
        options_.SetIntraOpNumThreads(threads); options_.SetInterOpNumThreads(1);
        options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        // Sleeping idle workers avoid stealing time from the DDS threads.
        options_.AddConfigEntry("session.intra_op.allow_spinning", "0");
        session_=std::make_unique<Ort::Session>(env_,path.c_str(),options_);
        bind(true); bind(false);
    }
    void run() override {
        for (auto& [tensor,buffer] : int32_)
            for (size_t k=0;k<buffer.size();++k) buffer[k]=static_cast<int32_t>(tensor->i[k]);
        session_->Run(Ort::RunOptions{nullptr},inputPtrs_.data(),in_.data(),in_.size(),
                      outputPtrs_.data(),out_.data(),out_.size());
        for (auto& [tensor,buffer] : int32_) std::copy(buffer.begin(),buffer.end(),tensor->i.begin());
        for (const auto& [name,t] : outputs)
            for (float value : t.f) require(std::isfinite(value), "Non-finite model output " + name);
    }
};
std::unique_ptr<Session> onnxSession(const std::string& path,int threads) { return std::make_unique<Onnx>(path,threads); }
}
