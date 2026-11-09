// 地面过滤节点的节点级测试：在隔离 ROS 域里发布合成点云和雷达里程计，检查输出点云。
// 覆盖：去地面保留墙、header 与字段布局不变、其余字段原样复制；没有里程计、关闭开关、frame 错误时整帧原样转发。
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "ground_filter_node.hpp"

using namespace std::chrono_literals;

namespace
{
int failures = 0;
void check(bool ok, const char *what)
{
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
    failures += ok ? 0 : 1;
}

// x y z intensity，16 字节每点；地面环加一堵 6 m 处的墙。返回点数。强度字段记录点序号，用来核对原样复制。
sensor_msgs::msg::PointCloud2 makeCloud(const std::string &frame, rclcpp::Time stamp, std::size_t &n_wall)
{
    std::vector<float> pts;
    auto add = [&pts](float x, float y, float z) {
        pts.insert(pts.end(), {x, y, z, static_cast<float>(pts.size() / 4)});
    };
    for (int a = 0; a < 360; ++a)
        for (int k = 0; k < 30; ++k)
        {
            const double r = 1.0 + 0.3 * k, t = a * 3.14159265358979 / 180.0;
            add(static_cast<float>(r * std::cos(t)), static_cast<float>(r * std::sin(t)), -1.27f);
        }
    n_wall = 0;
    for (int y = -15; y <= 15; ++y)
        for (int z = 3; z < 15; ++z)
        {
            add(6.0f, 0.1f * y, -1.27f + 0.1f * z);
            ++n_wall;
        }
    sensor_msgs::msg::PointCloud2 c;
    c.header.frame_id = frame;
    c.header.stamp = stamp;
    c.height = 1;
    c.width = static_cast<std::uint32_t>(pts.size() / 4);
    c.point_step = 16;
    c.row_step = c.width * 16;
    c.is_dense = true;
    const char *names[4] = {"x", "y", "z", "intensity"};
    for (int i = 0; i < 4; ++i)
    {
        sensor_msgs::msg::PointField f;
        f.name = names[i];
        f.offset = 4 * i;
        f.datatype = sensor_msgs::msg::PointField::FLOAT32;
        f.count = 1;
        c.fields.push_back(f);
    }
    c.data.resize(pts.size() * 4);
    std::memcpy(c.data.data(), pts.data(), c.data.size());
    return c;
}

nav_msgs::msg::Odometry makeOdom(rclcpp::Time stamp)
{
    nav_msgs::msg::Odometry o;
    o.header.frame_id = "map";
    o.header.stamp = stamp;
    o.pose.pose.position.z = 0.0;
    o.pose.pose.orientation.w = 1.0;
    return o;
}

struct Rig
{
    std::shared_ptr<Component_Ground_Filter> filter;
    rclcpp::Node::SharedPtr helper;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub;
    rclcpp::executors::SingleThreadedExecutor exec;
    sensor_msgs::msg::PointCloud2 got;
    bool received = false;

    explicit Rig(bool enabled)
    {
        rclcpp::NodeOptions opt;
        opt.append_parameter_override("ground_filter.enabled", enabled);
        filter = std::make_shared<Component_Ground_Filter>(opt);
        helper = std::make_shared<rclcpp::Node>("ground_filter_test_helper");
        cloud_pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", rclcpp::SensorDataQoS());
        odom_pub = helper->create_publisher<nav_msgs::msg::Odometry>("/odometry/primary_lidar", rclcpp::SensorDataQoS());
        sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered_nonground", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
                got = *m;
                received = true;
            });
        exec.add_node(filter);
        exec.add_node(helper);
    }

    // 反复发布直到收到输出或超时，DDS 发现需要时间
    bool run(const sensor_msgs::msg::PointCloud2 &cloud, bool with_odom)
    {
        received = false;
        const auto end = std::chrono::steady_clock::now() + 8s;
        while (!received && std::chrono::steady_clock::now() < end)
        {
            if (with_odom)
                odom_pub->publish(makeOdom(cloud.header.stamp));
            cloud_pub->publish(cloud);
            exec.spin_some(50ms);
            std::this_thread::sleep_for(20ms);
        }
        return received;
    }
};
}  // namespace

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    std::size_t n_wall = 0;
    {
        Rig rig(true);
        const auto cloud = makeCloud("map", rig.helper->now(), n_wall);
        const bool ok = rig.run(cloud, true);
        check(ok, "filtered cloud is published");
        if (ok)
        {
            check(rig.got.header.frame_id == "map" && rig.got.point_step == cloud.point_step && rig.got.fields.size() == cloud.fields.size(),
                  "header frame, point step and field layout are preserved");
            check(rig.got.width < cloud.width, "ground points are removed");
            std::size_t wall_kept = 0;
            bool intensity_ok = true;
            for (std::size_t i = 0; i < rig.got.width; ++i)
            {
                float v[4];
                std::memcpy(v, rig.got.data.data() + i * 16, 16);
                if (std::fabs(v[0] - 6.0f) < 1e-4f)
                    ++wall_kept;
                float orig[4];
                const std::size_t src = static_cast<std::size_t>(v[3]);
                std::memcpy(orig, cloud.data.data() + src * 16, 16);
                intensity_ok &= (orig[0] == v[0] && orig[1] == v[1] && orig[2] == v[2]);
            }
            check(wall_kept == n_wall, "every wall point above 0.3 m survives");
            check(intensity_ok, "kept points are byte-identical copies of the input points");
            check(rig.got.height == 1 && rig.got.row_step == rig.got.width * 16, "output is a valid unorganised cloud");
        }
    }
    {
        Rig rig(true);
        const auto cloud = makeCloud("map", rig.helper->now(), n_wall);
        const bool ok = rig.run(cloud, false);
        check(ok && rig.got.width == cloud.width, "no odometry: the frame is forwarded unchanged");
    }
    {
        Rig rig(false);
        const auto cloud = makeCloud("map", rig.helper->now(), n_wall);
        const bool ok = rig.run(cloud, true);
        check(ok && rig.got.width == cloud.width, "enabled=false: the frame is forwarded unchanged");
    }
    {
        Rig rig(true);
        const auto cloud = makeCloud("odom", rig.helper->now(), n_wall);
        const bool ok = rig.run(cloud, true);
        check(ok && rig.got.width == cloud.width, "wrong frame: the frame is forwarded unchanged");
    }
    rclcpp::shutdown();
    return failures ? 1 : 0;
}
