#pragma once
#include "g1_spatial_memory/memory.hpp"
#include <memory>
#include <string>

namespace rclcpp {class Node;}
namespace tf2_ros {class Buffer;}
namespace g1_spatial_memory {
struct LidarCounters {
    std::uint64_t frames{},processed{},tf_rejected{},body_rejected{},motion_rejected{},unknown{},occluded{},passed{},cleared{},input_rejected{};
    std::uint64_t ray_cells{},covered_cells{},cell_queries{},cell_points{},body_rays{};
};
class LidarAdapter {
public:
    LidarAdapter(rclcpp::Node&, tf2_ros::Buffer&, Memory&, const std::string& map_frame);
    ~LidarAdapter();
    bool enabled() const;
    // World-gravity Z of the lower measured sole in map metres. Valid only near its source pose.
    std::optional<double> sole_height(std::int64_t stamp_ns) const;
    // Caller validates the sole registered-cloud publisher and exact healthy LIO timestamp.
    // Keep all measured endpoints, including near/body returns. Never pass voxel means.
    void registered_scan(std::int64_t stamp_ns,const std::vector<Vec3>& map_returns);
    void on_pose();
    void reset();
    void prioritize(PointId id);
    LidarCounters counters() const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
