#include "point_lio_enhance/pointcloud_input.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <iterator>
#include <limits>

namespace
{
float readFloat(const uint8_t *source, bool swap)
{
    std::array<uint8_t, sizeof(float)> bytes;
    std::copy(source, source + sizeof(float), bytes.begin());
    if (swap)
        std::reverse(bytes.begin(), bytes.end());
    float value;
    std::memcpy(&value, bytes.data(), sizeof(value));
    return value;
}
} // namespace

bool decodeG1PointCloud(const sensor_msgs::msg::PointCloud2 &message, double blind_m,
                       double time_scale_to_ms, double max_scan_ms,
                       pcl::PointCloud<pcl::PointXYZINormal> &points, std::string &reason)
{
    points.clear();
    if (!std::isfinite(blind_m) || blind_m < 0.0 || !std::isfinite(time_scale_to_ms) ||
        time_scale_to_ms <= 0.0 || !std::isfinite(max_scan_ms) || max_scan_ms <= 0.0)
    {
        reason = "invalid point cloud decoder parameters";
        return false;
    }
    const uint64_t count = uint64_t(message.width) * message.height;
    if (count == 0 || count > 1000000 || message.point_step == 0 ||
        uint64_t(message.row_step) < uint64_t(message.width) * message.point_step ||
        uint64_t(message.row_step) * message.height > message.data.size())
    {
        reason = "empty, oversized or truncated PointCloud2 layout";
        return false;
    }
    const std::array<std::string, 5> names = {{"x", "y", "z", "intensity", "time"}};
    std::array<uint32_t, 5> offsets{};
    for (size_t field_index = 0; field_index < names.size(); ++field_index)
    {
        const auto field = std::find_if(message.fields.begin(), message.fields.end(),
                                       [&](const sensor_msgs::msg::PointField &item)
                                       { return item.name == names[field_index]; });
        if (field == message.fields.end() || field->datatype != 7 || field->count != 1 ||
            uint64_t(field->offset) + sizeof(float) > message.point_step)
        {
            reason = "missing or invalid float32 field: " + names[field_index];
            return false;
        }
        offsets[field_index] = field->offset;
    }
    const uint16_t endian_probe = 1;
    const bool host_big_endian = *reinterpret_cast<const uint8_t *>(&endian_probe) == 0;
    const bool swap = message.is_bigendian != host_big_endian;
    points.reserve(static_cast<size_t>(count));
    for (uint32_t row = 0; row < message.height; ++row)
    {
        for (uint32_t column = 0; column < message.width; ++column)
        {
            const uint8_t *data = message.data.data() + size_t(row) * message.row_step +
                                  size_t(column) * message.point_step;
            pcl::PointXYZINormal point{};
            point.x = readFloat(data + offsets[0], swap);
            point.y = readFloat(data + offsets[1], swap);
            point.z = readFloat(data + offsets[2], swap);
            point.intensity = readFloat(data + offsets[3], swap);
            const double time_ms = readFloat(data + offsets[4], swap) * time_scale_to_ms;
            if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
                continue;
            if (double(point.x) * point.x + double(point.y) * point.y +
                    double(point.z) * point.z <= blind_m * blind_m)
                continue;
            if (!std::isfinite(time_ms) || time_ms < 0.0 || time_ms > max_scan_ms)
            {
                points.clear();
                reason = "point time outside configured scan duration";
                return false;
            }
            point.curvature = static_cast<float>(time_ms);
            if (!std::isfinite(point.intensity))
                point.intensity = 0.0f;
            points.push_back(point);
        }
    }
    if (points.empty())
    {
        reason = "no finite points outside blind radius; sensor can be disabled or occluded";
        return false;
    }
    std::stable_sort(points.begin(), points.end(),
                     [](const pcl::PointXYZINormal &a, const pcl::PointXYZINormal &b)
                     { return a.curvature < b.curvature; });
    reason.clear();
    return true;
}

std::size_t trimPointsBeforeTime(pcl::PointCloud<pcl::PointXYZINormal> &points,
                                double frame_start_s, double committed_time_s)
{
    const auto first_retained = std::lower_bound(
        points.points.begin(), points.points.end(), committed_time_s,
        [frame_start_s](const pcl::PointXYZINormal &point, double cutoff_s)
        {
            return frame_start_s + double(point.curvature) / 1000.0 < cutoff_s;
        });
    const std::size_t removed = std::distance(points.points.begin(), first_retained);
    if (removed > 0)
    {
        points.points.erase(points.points.begin(), first_retained);
        points.width = static_cast<uint32_t>(points.size());
        points.height = 1;
    }
    return removed;
}
