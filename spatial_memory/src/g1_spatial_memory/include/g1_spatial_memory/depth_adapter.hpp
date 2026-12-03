#pragma once

#include "g1_spatial_memory/visibility.hpp"
#include <functional>
#include <memory>
#include <string>

namespace rclcpp { class Node; }
namespace tf2_ros { class Buffer; }

namespace g1_spatial_memory {

struct DepthCounters {
    std::uint64_t images{}, processed{}, rejected{}, matched{}, shadowed{}, passed{}, unknown{};
};

// Called only by the node's single-thread executor. trust_time validates an LIO session at
// the *measurement* timestamp. No callback in this adapter moves the robot or broadcasts TF.
class DepthAdapter {
public:
    DepthAdapter(rclcpp::Node &node, tf2_ros::Buffer &tf, Memory &memory,
                 std::function<bool(std::int64_t)> trust_time,
                 const std::string &map_frame = "map");
    ~DepthAdapter();
    void on_pose();
    void prioritize(PointId id);  // Recheck recently queried points in subsequent depth frames.
    RegisteredBodyMask body_mask(std::int64_t stamp_ns) const;
    DepthCounters counters() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace g1_spatial_memory
