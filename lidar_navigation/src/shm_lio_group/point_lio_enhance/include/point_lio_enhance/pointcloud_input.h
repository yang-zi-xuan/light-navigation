#pragma once

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <cstddef>
#include <string>

// G1 内置驱动以 float32 time 表达帧首之后的纳秒偏移。解析器校验布局及时间，
// 使用 memcpy 支持 point_step=22 的非对齐字段，拒绝无逐点时刻的数据。
bool decodeG1PointCloud(const sensor_msgs::msg::PointCloud2 &message, double blind_m,
                       double time_scale_to_ms, double max_scan_ms,
                       pcl::PointCloud<pcl::PointXYZINormal> &points, std::string &reason);

// 输入按 curvature 毫秒偏移升序排列。裁去绝对时刻早于已提交滤波时间的点，
// 等时刻点保留；原帧起始时刻、点偏移和其余字段保持不变，返回裁剪点数。
std::size_t trimPointsBeforeTime(pcl::PointCloud<pcl::PointXYZINormal> &points,
                                double frame_start_s, double committed_time_s);
