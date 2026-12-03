#pragma once
#include "g1_spatial_memory/memory.hpp"
#include <array>
#include <deque>
#include <unordered_map>
#include <unordered_set>

namespace g1_spatial_memory {
struct LidarCapsule {
    Vec3 a,b;
    double radius{}; // Full swept envelope, metres.
    bool sensor_housing{};
    double rigid_guard_radius{}; // Zero keeps the entire envelope as an unconditional veto.
};
struct ScanPose { Vec3 xyz; std::array<double,4> xyzw; };
bool slow_scan(const std::array<ScanPose,3>& poses);
bool body_shadows(Vec3 origin, Vec3 target, const std::vector<LidarCapsule>& body);
// Registered publications may skip one or two of the configured 10 Hz LIO scans.
bool accepted_lidar_interval(std::int64_t elapsed_ns);

// Angular cells locate real returns; evidence is decided using the original continuous directions.
class LidarVisibility {
public:
    // Individual ID queries and rigid-margin verification share one scan index.
    explicit LidarVisibility(Vec3 origin,const std::vector<Vec3>& returns,bool index_directions=true);
    void prepare_directions() const;
    Evidence classify(Vec3 target) const;
    const std::vector<Vec3>& returns() const { return returns_; }
private:
    struct Ray { double az,el,r; };
    struct Cell { std::vector<Ray> rays; bool crowded{}; };
    Vec3 origin_;
    mutable std::unordered_map<int,Cell> cells_;
    mutable bool indexed_{};
    std::vector<Vec3> returns_;
};

// This short-lived occupancy index only vetoes negative evidence. All map points
// and per-scan angular tests keep the measured continuous coordinates.
class RecentLidarReturns {
public:
    void update(std::int64_t stamp,Vec3 origin,const std::vector<Vec3>& returns);
    bool near(Vec3 position) const;
    std::int64_t latest_near(Vec3 position) const;
private:
    struct Frame { std::int64_t stamp; std::vector<std::uint64_t> cells; };
    std::deque<Frame> frames_;
    std::unordered_map<std::uint64_t,std::int64_t> latest_;
    std::int64_t overflow_until_{};
};

struct VisibilityCounts {
    std::uint64_t unknown{},occluded{},passed{},cleared{};
    std::uint64_t ray_cells{},covered_cells{},cell_queries{},cell_points{},body_rays{};
};

// Trace measured rays through occupied cells and verify per-point source times.
class LidarSearch {
public:
    LidarSearch();
    ~LidarSearch();
    void scan(Memory&,const LidarVisibility&,const RecentLidarReturns&,Vec3 origin,const std::vector<LidarCapsule>& mask,
              const std::deque<PointId>& requested,std::int64_t stamp,bool allow_pass,unsigned work,
              bool prioritize_changes=true);
    const VisibilityCounts& counts() const { return counts_; }
    void reset();
private:
    struct Volume;
    std::unique_ptr<Volume> volume_;
    VisibilityCounts counts_;
};
}
