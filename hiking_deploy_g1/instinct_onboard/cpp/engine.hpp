#pragma once
#include <NvInfer.h>
#include <NvInferPlugin.h>
#include <cuda_runtime_api.h>
#include <fstream>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

inline void require(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error(message);
}
inline void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
inline void cudaCheck(cudaError_t e) { require(e == cudaSuccess, cudaGetErrorString(e)); }
struct TrtLogger : nvinfer1::ILogger {
    void log(Severity s, const char* text) noexcept override {
        if (s <= Severity::kWARNING) std::cerr << "TensorRT: " << text << '\n';
    }
};

class Engine {
    TrtLogger logger_;
    std::unique_ptr<nvinfer1::IRuntime> runtime_;
    std::unique_ptr<nvinfer1::ICudaEngine> engine_;
    std::unique_ptr<nvinfer1::IExecutionContext> context_;
    cudaStream_t stream_{};
    cudaGraph_t graph_{};
    cudaGraphExec_t graph_exec_{};
    std::vector<void*> device_;
public:
    struct Binding { std::string name; bool input; size_t size; float* data; std::vector<int> shape; };
    const std::string path;
    std::vector<Binding> bindings;
    explicit Engine(const std::string& path):path(path) {
        std::ifstream f(path, std::ios::binary);
        require(bool(f), "Missing engine: " + path + "; run build_tensorrt.py --all");
        std::vector<char> bytes((std::istreambuf_iterator<char>(f)), {});
        initLibNvInferPlugins(&logger_, "");
        runtime_.reset(nvinfer1::createInferRuntime(logger_));
        require(bool(runtime_), "Cannot create TensorRT runtime");
        engine_.reset(runtime_->deserializeCudaEngine(bytes.data(), bytes.size()));
        require(bool(engine_), "Cannot load engine: " + path);
        context_.reset(engine_->createExecutionContext());
        require(bool(context_), "Cannot create TensorRT context");
        cudaCheck(cudaStreamCreate(&stream_));
        for (int i = 0; i < engine_->getNbBindings(); ++i) {
            require(engine_->getBindingDataType(i) == nvinfer1::DataType::kFLOAT, "Expected FP32 engine I/O");
            auto shape = engine_->getBindingDimensions(i);
            size_t count = 1;
            std::vector<int> dimensions;
            for (int j = 0; j < shape.nbDims; ++j) {
                require(shape.d[j] > 0, "Build engine with fixed batch-one input dimensions");
                count *= shape.d[j];
                dimensions.push_back(shape.d[j]);
            }
            float* host = nullptr;
            void* dev = nullptr;
            cudaCheck(cudaMallocHost(reinterpret_cast<void**>(&host), count * sizeof(float)));
            cudaCheck(cudaMalloc(&dev, count * sizeof(float)));
            std::fill(host, host + count, 0.f);
            bindings.push_back({engine_->getBindingName(i), engine_->bindingIsInput(i), count, host, dimensions});
            device_.push_back(dev);
        }
        run();
        const char* mode = std::getenv("G1_CUDA_GRAPH");
        if (!mode || std::string(mode) != "0") {
            cudaCheck(cudaStreamBeginCapture(stream_, cudaStreamCaptureModeGlobal));
            submit();
            cudaCheck(cudaStreamEndCapture(stream_, &graph_));
            cudaCheck(cudaGraphInstantiate(&graph_exec_, graph_, nullptr, nullptr, 0));
            run();
        }
        std::cout << "Engine CUDA graph=" << bool(graph_exec_) << " path=" << path << std::endl;
    }
    Engine(const Engine&) = delete;
    ~Engine() {
        if (stream_) cudaStreamSynchronize(stream_);
        if (graph_exec_) cudaGraphExecDestroy(graph_exec_);
        if (graph_) cudaGraphDestroy(graph_);
        for (auto p : device_) cudaFree(p);
        for (auto& b : bindings) cudaFreeHost(b.data);
        if (stream_) cudaStreamDestroy(stream_);
    }
    Binding& input(const std::string& name = "") {
        for (auto& b : bindings) if (b.input && (name.empty() || b.name == name)) return b;
        throw std::runtime_error("Engine input missing: " + name);
    }
    Binding& output(const std::string& name = "") {
        Binding* result = nullptr;
        for (auto& b : bindings) if (!b.input && (name.empty() || b.name == name)) {
            require(!result, "Expected one output per model; select it by name");
            result = &b;
        }
        require(result, "Engine output missing: " + name);
        return *result;
    }
    void run() {
        if (graph_exec_) cudaCheck(cudaGraphLaunch(graph_exec_, stream_));
        else submit();
        cudaCheck(cudaStreamSynchronize(stream_));
    }
private:
    void submit() {
        for (size_t i = 0; i < bindings.size(); ++i) if (bindings[i].input)
            cudaCheck(cudaMemcpyAsync(device_[i], bindings[i].data, bindings[i].size * sizeof(float), cudaMemcpyHostToDevice, stream_));
        require(context_->enqueueV2(device_.data(), stream_, nullptr), "TensorRT inference failed");
        for (size_t i = 0; i < bindings.size(); ++i) if (!bindings[i].input)
            cudaCheck(cudaMemcpyAsync(bindings[i].data, device_[i], bindings[i].size * sizeof(float), cudaMemcpyDeviceToHost, stream_));
    }
};
