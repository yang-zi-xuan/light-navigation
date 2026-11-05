#include "point_lio_enhance/preprocess.h"
#include "point_lio_enhance/pointcloud_input.h"

bool Preprocess::process(const sensor_msgs::msg::PointCloud2 &message,
                         PointCloudXYZI::Ptr &output, double &frame_start, std::string &reason)
{
    static const double scales_to_ms[] = {1000.0, 1.0, 0.001, 0.000001};
    if (time_unit < 0 || time_unit > 3)
    {
        reason = "preprocess.timestamp_unit must be in [0,3]";
        return false;
    }
    output.reset(new PointCloudXYZI());
    if (!decodeG1PointCloud(message, blind, scales_to_ms[time_unit], max_scan_ms, *output, reason))
        return false;
    frame_start = double(message.header.stamp.sec) + double(message.header.stamp.nanosec) * 1e-9;
    return true;
}