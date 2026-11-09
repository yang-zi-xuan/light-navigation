#pragma once
// 在 ROG-Map 之前去掉地面点：订阅 /cloud_registered（map 系配准点云），逐帧做地面分割，
// 发布去掉地面点的 /cloud_registered_nonground。ROG-Map 的 ros_callback.cloud_topic 指向后者，
// 坡面与碎石地面就不再被累积成障碍窗口里的厚层。定位链路不被修改，/cloud_registered 本身原样保留给其他使用者。
//
// 接口：
//   订阅 ground_filter.cloud_topic（默认 /cloud_registered），SensorDataQoS，map 系，要求 float32 的 x y z 字段。
//   订阅 ground_filter.odom_topic（默认 /odometry/primary_lidar），SensorDataQoS，map 系，位置为雷达原点，用于方位和高度参考。
//   发布 ground_filter.output_topic（默认 /cloud_registered_nonground），SensorDataQoS，header 与字段布局与输入一致，
//   只保留非地面点，点的其余字段原样复制。
// 失效处理：没有里程计、里程计比点云旧 odom_timeout_s 以上、点数过少、没有种子面、字段不合法时，整帧原样转发，
// 行为等同没有这个节点。状态日志每 stats_period_s 秒一行，含处理帧数、放行帧数、去除比例和单帧耗时。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "ground_segmentation.hpp"

class Component_Ground_Filter : public rclcpp::Node
{
public:
    explicit Component_Ground_Filter(const rclcpp::NodeOptions &options) : Node("ground_filter", options)
    {
        const auto cloud_topic = param<std::string>("ground_filter.cloud_topic", "/cloud_registered");
        const auto odom_topic = param<std::string>("ground_filter.odom_topic", "/odometry/primary_lidar");
        const auto output_topic = param<std::string>("ground_filter.output_topic", "/cloud_registered_nonground");
        enabled_ = param<bool>("ground_filter.enabled", true);
        odom_timeout_s_ = param<double>("ground_filter.odom_timeout_s", 0.5);
        min_points_ = param<int>("ground_filter.min_points", 200);
        stats_period_s_ = param<double>("ground_filter.stats_period_s", 5.0);
        g1_navigation::GroundSegmentationConfig c;
        c.nominal_drop_m = param<double>("ground_filter.nominal_drop_m", c.nominal_drop_m);
        c.bin_deg = param<double>("ground_filter.bin_deg", c.bin_deg);
        c.seed_r_m = param<double>("ground_filter.seed_r_m", c.seed_r_m);
        c.seed_min_r_m = param<double>("ground_filter.seed_min_r_m", c.seed_min_r_m);
        c.seed_gate_m = param<double>("ground_filter.seed_gate_m", c.seed_gate_m);
        c.seed_min_points = param<int>("ground_filter.seed_min_points", c.seed_min_points);
        c.tol0_m = param<double>("ground_filter.tol0_m", c.tol0_m);
        c.tol_per_m = param<double>("ground_filter.tol_per_m", c.tol_per_m);
        c.max_slope_deg = param<double>("ground_filter.max_slope_deg", c.max_slope_deg);
        c.gap_gain_m_per_m = param<double>("ground_filter.gap_gain_m_per_m", c.gap_gain_m_per_m);
        c.gap_cap_m = param<double>("ground_filter.gap_cap_m", c.gap_cap_m);
        c.max_extrap_m = param<double>("ground_filter.max_extrap_m", c.max_extrap_m);
        c.below_m = param<double>("ground_filter.below_m", c.below_m);
        c.track_gain = param<double>("ground_filter.track_gain", c.track_gain);
        c.slope_gain = param<double>("ground_filter.slope_gain", c.slope_gain);
        c.min_dr_m = param<double>("ground_filter.min_dr_m", c.min_dr_m);
        c.nbr_bins = param<int>("ground_filter.nbr_bins", c.nbr_bins);
        c.nbr_min = param<int>("ground_filter.nbr_min", c.nbr_min);
        c.nbr_gap_m = param<double>("ground_filter.nbr_gap_m", c.nbr_gap_m);
        c.nbr_extra_m = param<double>("ground_filter.nbr_extra_m", c.nbr_extra_m);
        c.max_range_m = param<double>("ground_filter.max_range_m", c.max_range_m);
        if (!(c.bin_deg > 0.5 && c.bin_deg < 30.0) || !(c.max_slope_deg > 0.0 && c.max_slope_deg < 60.0) ||
            !(c.min_dr_m > 0.0) || !(c.seed_r_m > c.seed_min_r_m))
        {
            RCLCPP_ERROR(get_logger(), "Invalid ground_filter parameters, the filter forwards every frame unchanged");
            enabled_ = false;
        }
        segmenter_.setConfig(c);

        const auto qos = rclcpp::SensorDataQoS();
        pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, qos);
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, qos, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onOdom(*m); });
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            cloud_topic, qos, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onCloud(m); });
        last_stats_ = now();
        RCLCPP_INFO(get_logger(), "ground filter %s: %s -> %s, lidar origin from %s", enabled_ ? "on" : "off (forwarding)",
                    cloud_topic.c_str(), output_topic.c_str(), odom_topic.c_str());
    }

private:
    // Foxy 的 declare_parameter 不保证返回生效值，先声明再读取
    template <typename T>
    T param(const std::string &name, const T &fallback)
    {
        declare_parameter(name, fallback);
        T value = fallback;
        get_parameter(name, value);
        return value;
    }

    void onOdom(const nav_msgs::msg::Odometry &m)
    {
        if (m.header.frame_id != "map")
            return;
        const auto &p = m.pose.pose.position;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            return;
        std::lock_guard<std::mutex> lk(odom_mu_);
        origin_[0] = p.x;
        origin_[1] = p.y;
        origin_[2] = p.z;
        odom_stamp_ns_ = rclcpp::Time(m.header.stamp).nanoseconds();
        have_odom_ = true;
    }

    // 点云字段 x y z 的字节偏移，要求都是 float32。不满足返回 false。
    static bool xyzOffsets(const sensor_msgs::msg::PointCloud2 &c, std::size_t off[3])
    {
        int found = 0;
        for (const auto &f : c.fields)
        {
            const int axis = (f.name == "x") ? 0 : (f.name == "y") ? 1 : (f.name == "z") ? 2 : -1;
            if (axis < 0)
                continue;
            if (f.datatype != sensor_msgs::msg::PointField::FLOAT32 || f.count != 1)
                return false;
            off[axis] = f.offset;
            ++found;
        }
        return found == 3 && off[0] + 4 <= c.point_step && off[1] + 4 <= c.point_step && off[2] + 4 <= c.point_step;
    }

    void forward(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &in)
    {
        pub_->publish(*in);
        ++passthrough_;
    }

    void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &in)
    {
        const auto t0 = std::chrono::steady_clock::now();
        std::size_t off[3] = {0, 0, 0};
        const std::size_t n = static_cast<std::size_t>(in->width) * in->height;
        double origin[3];
        bool usable = enabled_ && in->header.frame_id == "map" && n >= static_cast<std::size_t>(min_points_) &&
                      in->data.size() >= n * in->point_step && xyzOffsets(*in, off);
        if (usable)
        {
            std::lock_guard<std::mutex> lk(odom_mu_);
            const double age = std::abs(static_cast<double>(rclcpp::Time(in->header.stamp).nanoseconds() - odom_stamp_ns_)) * 1e-9;
            usable = have_odom_ && age <= odom_timeout_s_;
            std::copy(origin_, origin_ + 3, origin);
        }
        if (!usable)
        {
            forward(in);
            return;
        }
        // 把 x y z 抽成紧凑数组，点结构里其他字段与分割无关
        xyz_.resize(n * 3);
        const std::uint8_t *base = in->data.data();
        for (std::size_t i = 0; i < n; ++i)
        {
            const std::uint8_t *p = base + i * in->point_step;
            std::memcpy(&xyz_[i * 3 + 0], p + off[0], 4);
            std::memcpy(&xyz_[i * 3 + 1], p + off[1], 4);
            std::memcpy(&xyz_[i * 3 + 2], p + off[2], 4);
        }
        if (!segmenter_.segment(xyz_.data(), n, 3, origin, ground_))
        {
            forward(in);
            return;
        }
        auto out = std::make_unique<sensor_msgs::msg::PointCloud2>();
        out->header = in->header;
        out->fields = in->fields;
        out->is_bigendian = in->is_bigendian;
        out->point_step = in->point_step;
        out->is_dense = in->is_dense;
        std::size_t kept = 0;
        for (std::size_t i = 0; i < n; ++i)
            kept += ground_[i] ? 0 : 1;
        out->data.resize(kept * in->point_step);
        std::size_t w = 0;
        for (std::size_t i = 0; i < n; ++i)
        {
            if (ground_[i])
                continue;
            std::memcpy(out->data.data() + w * in->point_step, base + i * in->point_step, in->point_step);
            ++w;
        }
        out->height = 1;
        out->width = static_cast<std::uint32_t>(kept);
        out->row_step = out->width * out->point_step;
        pub_->publish(std::move(out));
        ++filtered_;
        points_in_ += n;
        points_removed_ += n - kept;
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        ms_sum_ += ms;
        ms_max_ = std::max(ms_max_, ms);
        logStats();
    }

    void logStats()
    {
        const auto t = now();
        if ((t - last_stats_).seconds() < stats_period_s_)
            return;
        RCLCPP_INFO(get_logger(), "Ground filter: %zu frames filtered, %zu forwarded unchanged, removed %.1f%% of points, %.2f ms mean %.2f ms max per frame",
                    filtered_, passthrough_, points_in_ ? 100.0 * points_removed_ / points_in_ : 0.0,
                    filtered_ ? ms_sum_ / filtered_ : 0.0, ms_max_);
        filtered_ = passthrough_ = points_in_ = points_removed_ = 0;
        ms_sum_ = ms_max_ = 0.0;
        last_stats_ = t;
    }

    bool enabled_ = true;
    double odom_timeout_s_ = 0.5;
    int min_points_ = 200;
    double stats_period_s_ = 5.0;
    g1_navigation::GroundSegmenter segmenter_;
    std::vector<float> xyz_;
    std::vector<std::uint8_t> ground_;
    std::mutex odom_mu_;
    double origin_[3] = {0, 0, 0};
    std::int64_t odom_stamp_ns_ = 0;
    bool have_odom_ = false;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Time last_stats_{0, 0, RCL_ROS_TIME};
    std::size_t filtered_ = 0, passthrough_ = 0, points_in_ = 0, points_removed_ = 0;
    double ms_sum_ = 0.0, ms_max_ = 0.0;
};
