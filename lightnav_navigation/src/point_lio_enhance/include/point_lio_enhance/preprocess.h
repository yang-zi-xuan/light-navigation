#pragma once
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <string>

using PointType = pcl::PointXYZINormal;
using PointCloudXYZI = pcl::PointCloud<PointType>;

// 本迁移仅接入 G1 已有 PointCloud2，保留参数名称供旧 LIO 配置加载。
class Preprocess
{
  public:
    bool process(const sensor_msgs::msg::PointCloud2 &message,
                 PointCloudXYZI::Ptr &output, double &frame_start, std::string &reason);
    int lidar_type = 1;
    int point_filter_num = 1;
    int N_SCANS = 4;
    int SCAN_RATE = 10;
    int time_unit = 3;
    double blind = 0.3;
    double max_scan_ms = 200.0;
};