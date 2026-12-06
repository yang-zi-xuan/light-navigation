#include "panorama_cuda.hpp"
#include "panorama_projection.hpp"
#include <cuda_runtime.h>
#include <nvbufsurface.h>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace {
void check(cudaError_t status, const char* operation) {
    if (status != cudaSuccess)
        throw std::runtime_error(std::string(operation) + ": " + cudaGetErrorString(status));
}

__device__ float sample(const uint8_t* src, int w, int h, float x, float y) {
    x = fminf(w - 1.f, fmaxf(0.f, x));
    y = fminf(h - 1.f, fmaxf(0.f, y));
    const int ix = static_cast<int>(x), iy = static_cast<int>(y);
    const int nx = min(ix + 1, w - 1), ny = min(iy + 1, h - 1);
    const float dx = x - ix, dy = y - iy;
    const float a = src[iy * w + ix] * (1.f - dx) + src[iy * w + nx] * dx;
    const float b = src[ny * w + ix] * (1.f - dx) + src[ny * w + nx] * dx;
    return a * (1.f - dy) + b * dy;
}

__global__ void warp(const panorama::Point* maps, const uint8_t* src, uint8_t* dest,
                     int w, int h, int stride, int step) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= w || y >= h) return;
    const auto& map = maps[(y * step + step / 2) * stride + x * step + step / 2];
    const float sub = (step - 1) * 0.5f;
    float color = 0;
    if (map.weight > 0)
        color += map.weight * sample(src, w, h, (map.ax - sub) / step, (map.ay - sub) / step);
    if (map.weight < 1)
        color += (1.f - map.weight) * sample(src, w, h, (map.bx - sub) / step, (map.by - sub) / step);
    dest[y * w + x] = static_cast<uint8_t>(color + 0.5f);
}

struct BufferView {
    GstBuffer* buffer;
    GstMapInfo info{};
    NvBufSurface* surface = nullptr;
    bool planes_mapped = false;
    explicit BufferView(GstBuffer* b) : buffer(b) {
        if (!gst_buffer_map(buffer, &info, GST_MAP_READ))
            throw std::runtime_error("cannot read NVMM surface descriptor");
    }
    void map_planes() {
        if (info.size < sizeof(NvBufSurface)) throw std::runtime_error("expected NVMM surface descriptor");
        surface = reinterpret_cast<NvBufSurface*>(info.data);
        if (surface->batchSize != 1 || !surface->surfaceList ||
            surface->surfaceList[0].planeParams.num_planes != 3 ||
            surface->surfaceList[0].layout != NVBUF_LAYOUT_PITCH)
            throw std::runtime_error("expected pitch-linear I420 Jetson surface");
        if (NvBufSurfaceMap(surface, 0, -1, NVBUF_MAP_READ_WRITE) != 0)
            throw std::runtime_error("cannot map I420 surface");
        planes_mapped = true;
        if (NvBufSurfaceSyncForCpu(surface, 0, -1) != 0)
            throw std::runtime_error("cannot sync decoded surface");
    }
    ~BufferView() {
        if (planes_mapped) NvBufSurfaceUnMap(surface, 0, -1);
        gst_buffer_unmap(buffer, &info);
    }
};
}

struct PanoramaCuda::State {
    cudaStream_t stream = nullptr;
    panorama::Point* map = nullptr;
    uint8_t* input = nullptr;
    uint8_t* output = nullptr;
    ~State() {
        if (stream) cudaStreamSynchronize(stream);
        if (output) cudaFree(output);
        if (input) cudaFree(input);
        if (map) cudaFree(map);
        if (stream) cudaStreamDestroy(stream);
    }
};

PanoramaCuda::PanoramaCuda(const PanoramaCalibration& c) : state_(new State) {
    const auto maps = panorama::calibrated_map(c.v3, c.src_w, c.src_h, c.dst_w, c.dst_h,
                                               c.offset_x, c.offset_y, width, height, 180.0, c.camera_down);
    if (maps.points.size() != static_cast<size_t>(width * height))
        throw std::runtime_error("insufficient panorama map");
    auto& s = *state_;
    int lowest, highest;
    check(cudaDeviceGetStreamPriorityRange(&lowest, &highest), "CUDA priority range");
    check(cudaStreamCreateWithPriority(&s.stream, cudaStreamNonBlocking, lowest), "CUDA panorama stream");
    const size_t map_bytes = maps.points.size() * sizeof(panorama::Point);
    const size_t image_bytes = width * height * 3 / 2;
    check(cudaMalloc(&s.map, map_bytes), "allocate calibration map");
    check(cudaMalloc(&s.input, image_bytes), "allocate input planes");
    check(cudaMalloc(&s.output, image_bytes), "allocate output planes");
    check(cudaMemcpy(s.map, maps.points.data(), map_bytes, cudaMemcpyHostToDevice), "upload calibration map");
}
PanoramaCuda::~PanoramaCuda() = default;

void PanoramaCuda::render(GstBuffer* buffer) {
    BufferView view(buffer);
    view.map_planes();
    auto& surface = view.surface->surfaceList[0];
    auto& s = *state_;
    const dim3 block(32, 8);
    int offset = 0;
    for (int plane = 0; plane < 3; ++plane) {
        const int step = plane ? 2 : 1;
        const int w = width / step, h = height / step;
        if (surface.planeParams.width[plane] != static_cast<unsigned>(w) ||
            surface.planeParams.height[plane] != static_cast<unsigned>(h))
            throw std::runtime_error("unexpected I420 plane dimensions");
        void* addr = surface.mappedAddr.addr[plane];
        const auto pitch = surface.planeParams.pitch[plane];
        check(cudaMemcpy2DAsync(s.input + offset, w, addr, pitch, w, h, cudaMemcpyHostToDevice, s.stream),
              "upload decoded plane");
        const dim3 grid((w + block.x - 1) / block.x, (h + block.y - 1) / block.y);
        warp<<<grid, block, 0, s.stream>>>(s.map, s.input + offset, s.output + offset, w, h, width, step);
        check(cudaGetLastError(), "project and feather panorama");
        check(cudaMemcpy2DAsync(addr, pitch, s.output + offset, w, w, h, cudaMemcpyDeviceToHost, s.stream),
              "copy panorama to JPEG surface");
        offset += w * h;
    }
    check(cudaStreamSynchronize(s.stream), "finish panorama before JPEG encoding");
    if (NvBufSurfaceSyncForDevice(view.surface, 0, -1) != 0)
        throw std::runtime_error("cannot sync panorama surface for NVJPEG");
}
