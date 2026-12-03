#pragma once

#include "g1_spatial_memory/memory.hpp"

#include <array>
#include <cstdint>
#include <memory>

namespace g1_spatial_memory {

struct LioSupportStats {
    std::uint64_t stable_tests{}, suppressed{}, sparse_feature_kept{}, complete_frames{}, resets{};
    std::uint64_t native_frames{}, unsupported_tiles{}, fit_budget_skipped{};
    std::size_t tiles{}, stable_tiles{};
};

// All positions are measured map XYZ. This selector returns a decision, never a corrected XYZ.
class LioSurfaceSupport {
public:
    explicit LioSurfaceSupport(double radius_m);
    ~LioSurfaceSupport();
    void reset();
    void begin_frame(std::int64_t stamp, Vec3 base, const std::array<double,4>& quat_xyzw);
    bool keep(Vec3 registered);
    // Only accept centroids whose stamp has already passed the registered/pose/health gate.
    bool begin_native(std::int64_t stamp);
    void native_point(Vec3 centroid);
    LioSupportStats stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};
}
