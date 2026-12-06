#pragma once
#include <memory>
#include <string>
#include <array>
#include <gst/gst.h>

struct PanoramaCalibration {
    std::string v3;
    int src_w, src_h, dst_w, dst_h, offset_x, offset_y;
    std::array<double, 3> camera_down{{0, 1, 0}};
};

// Warp the three I420 planes of a single Jetson surface into the camera ERP.
class PanoramaCuda {
public:
    static constexpr int width = 1664;
    static constexpr int height = 832;
    explicit PanoramaCuda(const PanoramaCalibration& calibration);
    ~PanoramaCuda();
    void render(GstBuffer* buffer);
private:
    struct State;
    std::unique_ptr<State> state_;
};
