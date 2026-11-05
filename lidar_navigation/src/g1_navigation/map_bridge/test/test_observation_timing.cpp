#include "bridge_node.hpp"

#include <opencv2/imgcodecs.hpp>
#include <pcl_conversions/pcl_conversions.h>

#include <chrono>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <unistd.h>

class MapBridgeObservationTestPeer
{
  public:
    static void initialize(Component_Map_Bridge &node)
    {
        node.timer_->cancel();
        node.timerCallback();
    }
    static void cloud(Component_Map_Bridge &node, const sensor_msgs::msg::PointCloud2::SharedPtr &msg)
    {
        node.dynamicPointCloudCallback(msg);
    }
    static bool sourceReceived(const Component_Map_Bridge &node)
    {
        return node.obstacle_source_received_;
    }
};

static void require(bool value, const char *message)
{
    if (!value)
        throw std::runtime_error(message);
}

static int64_t stampNs(const builtin_interfaces::msg::Time &stamp)
{
    return rclcpp::Time(stamp).nanoseconds();
}

static sensor_msgs::msg::PointCloud2::SharedPtr cloud(int64_t stamp_ns, bool occupied, float x)
{
    pcl::PointCloud<pcl::PointXYZ> points;
    if (occupied)
        points.push_back(pcl::PointXYZ{x, 0.375f, 0.2f});
    auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pcl::toROSMsg(points, *msg);
    msg->header.frame_id = "map";
    msg->header.stamp = rclcpp::Time(stamp_ns);
    return msg;
}

template <class Predicate>
static void spinUntil(rclcpp::executors::SingleThreadedExecutor &executor, Predicate ready)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!ready() && std::chrono::steady_clock::now() < deadline)
    {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    require(ready(), "Timed out waiting for bridge publications");
}

static void checkObservationTiming(const std::filesystem::path &image_path)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("cloud_bridge.image_path", image_path.string()),
        rclcpp::Parameter("cloud_bridge.map_bounds_m", std::vector<double>{0, 1, 0, 1, -1, 1}),
        rclcpp::Parameter("cloud_bridge.image_resolution_m_per_pixel", 0.25),
        rclcpp::Parameter("cloud_bridge.map_resolution_m_per_cell", 0.25),
        rclcpp::Parameter("cloud_bridge.obstacle_height_reference", "ground_z"),
    });
    auto bridge = std::make_shared<Component_Map_Bridge>(options);
    MapBridgeObservationTestPeer::initialize(*bridge);

    auto listener = std::make_shared<rclcpp::Node>("map_bridge_observation_listener");
    std::vector<sdf_interfaces::msg::SdfMap> maps;
    std::vector<sdf_interfaces::msg::SdfObservation> observations;
    std::vector<sensor_msgs::msg::PointCloud2> obstacles;
    auto map_sub = listener->create_subscription<sdf_interfaces::msg::SdfMap>(
        "/sdf_map", rclcpp::QoS(10).reliable().transient_local(),
        [&](sdf_interfaces::msg::SdfMap::SharedPtr msg) { maps.push_back(*msg); });
    auto observation_sub = listener->create_subscription<sdf_interfaces::msg::SdfObservation>(
        "/g1/sdf_observation", rclcpp::QoS(10).reliable().transient_local(),
        [&](sdf_interfaces::msg::SdfObservation::SharedPtr msg) { observations.push_back(*msg); });
    auto obstacle_sub = listener->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/dynamic_obstacles", rclcpp::SensorDataQoS(),
        [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) { obstacles.push_back(*msg); });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(listener);
    spinUntil(executor, [&] { return maps.size() == 1; });
    require(maps.back().initialize && maps.back().revision == 1,
            "Initial full map has wrong revision");
    const auto discovery_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while ((map_sub->get_publisher_count() == 0 ||
            observation_sub->get_publisher_count() == 0 ||
            obstacle_sub->get_publisher_count() == 0) &&
           std::chrono::steady_clock::now() < discovery_deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

    const int64_t first_stamp = bridge->now().nanoseconds();
    MapBridgeObservationTestPeer::cloud(*bridge, cloud(first_stamp, true, 0.375f));
    spinUntil(executor, [&] { return maps.size() == 2 && observations.size() == 1 && obstacles.size() == 1; });
    require(MapBridgeObservationTestPeer::sourceReceived(*bridge) && maps.back().revision == 2 &&
                observations.back().revision == 2 &&
                stampNs(maps.back().header.stamp) == first_stamp &&
                stampNs(observations.back().header.stamp) == first_stamp &&
                stampNs(obstacles.back().header.stamp) == first_stamp &&
                obstacles.back().width > 0,
            "Changed geometry did not synchronize full map, heartbeat and obstacle source time");

    // An old snapshot with changed geometry must not change the current map.
    MapBridgeObservationTestPeer::cloud(*bridge, cloud(first_stamp, true, 0.875f));
    MapBridgeObservationTestPeer::cloud(*bridge, cloud(first_stamp - 1, false, 0));
    executor.spin_some();
    require(maps.size() == 2 && observations.size() == 1 && obstacles.size() == 1,
            "Repeated or older source time reprocessed geometry");

    MapBridgeObservationTestPeer::cloud(*bridge, cloud(first_stamp + 1, true, 0.375f));
    spinUntil(executor, [&] { return observations.size() == 2 && obstacles.size() == 2; });
    require(maps.size() == 2 && observations.back().revision == 2 &&
                stampNs(observations.back().header.stamp) == first_stamp + 1,
            "Unchanged geometry did not use lightweight same-revision heartbeat");

    MapBridgeObservationTestPeer::cloud(*bridge, cloud(first_stamp + 2, false, 0));
    spinUntil(executor, [&] { return maps.size() == 3 && observations.size() == 3 && obstacles.size() == 3; });
    require(maps.back().revision == 3 && observations.back().revision == 3 &&
                stampNs(maps.back().header.stamp) == first_stamp + 2 &&
                stampNs(observations.back().header.stamp) == first_stamp + 2 &&
                stampNs(obstacles.back().header.stamp) == first_stamp + 2 &&
                obstacles.back().width == 0,
            "Empty cloud failed to clear obstacles with a synchronized source time");
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    const auto image_path = std::filesystem::temp_directory_path() /
        ("g1_map_observation_" + std::to_string(getpid()) + ".pgm");
    int result = 0;
    try
    {
        require(cv::imwrite(image_path.string(), cv::Mat(4, 4, CV_8UC1, cv::Scalar(255))),
                "Failed to create temporary static map");
        checkObservationTiming(image_path);
        std::cout << "Map source time, empty cloud and SDF revision checks passed\n";
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        result = 1;
    }
    std::error_code error;
    std::filesystem::remove(image_path, error);
    rclcpp::shutdown();
    return result;
}
