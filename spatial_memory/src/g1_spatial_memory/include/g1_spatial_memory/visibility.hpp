#pragma once

#include "g1_spatial_memory/memory.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace g1_spatial_memory {

struct BodySphere {
    Vec3 center;
    double radius_m{};  // Includes collision and timing uncertainty, in the same frame as center.
};

struct RegisteredBodyMask {
    bool configured{};
    bool valid{};
    std::vector<BodySphere> spheres;
    bool contains(Vec3 map_point) const;
};

enum class DepthFormat { U16, Float32 };

struct DepthView {
    const std::uint8_t *bytes{};
    std::size_t size{};
    std::uint32_t width{}, height{}, stride{};
    DepthFormat format{DepthFormat::U16};
    bool big_endian{};
    double scale_m{};  // U16: measured metre/unit scale. Float32: 1 metre/unit.
    double fx{}, fy{}, cx{}, cy{};
    bool valid() const;
    double metres(std::uint32_t col, std::uint32_t row) const;
};

struct DepthLimits {
    double near_m{0.25}, far_m{4.0};
    double axial_tolerance_m{0.025};  // Combined measurement, pose and time error bound.
    double max_patch_span_m{0.02};   // Discontinuities veto positive AND negative evidence.
    double lateral_error_m{0.002};  // Upper bound on transverse registration error.
    double coverage_m{0.003};       // Independently qualified radius around a measured beam.
    bool valid() const;
};

// A complete, time-aligned conservative body mask is required. All arguments are in optical frame.
// This class examines the original unthinned depth pixels. It does not infer free space from holes.
class DepthVisibility {
public:
    DepthVisibility(DepthView image, DepthLimits limits, RegisteredBodyMask optical_body);
    bool ready() const { return ready_; }
    Evidence classify(Vec3 optical_point) const;

private:
    DepthView image_;
    DepthLimits limits_;
    RegisteredBodyMask body_;
    bool ready_{};
};
}  // namespace g1_spatial_memory
