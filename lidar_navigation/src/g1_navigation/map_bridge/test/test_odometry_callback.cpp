// 通过真实回调和 executor 检查时效拒绝及地图计算期间的高度接收。
#include "bridge_node.hpp"
#include <opencv2/imgcodecs.hpp>
#include <atomic>
#include <filesystem>
#include <future>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <unistd.h>

class MapBridgeOdometryTestPeer
{
  public:
    static void accept(Component_Map_Bridge &node, const nav_msgs::msg::Odometry::SharedPtr &msg)
    {
        node.odometryCallback(msg);
    }
    static bool reference(Component_Map_Bridge &node, double &height)
    {
        return node.currentHeightReference(height);
    }
    static rclcpp::CallbackGroup::SharedPtr mapGroup(Component_Map_Bridge &node)
    {
        return node.map_update_cb_group_;
    }
    static void cancelStaticTimer(Component_Map_Bridge &node) { node.timer_->cancel(); }
};

void require(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}

nav_msgs::msg::Odometry::SharedPtr odometry(int64_t stamp_ns, double height)
{
    auto msg = std::make_shared<nav_msgs::msg::Odometry>();
    msg->header.stamp = rclcpp::Time(stamp_ns);
    msg->header.frame_id = "map";
    msg->child_frame_id = "g1_lidar_base";
    msg->pose.pose.position.z = height;
    msg->pose.pose.orientation.w = 1.0;
    return msg;
}

void checkOdometryCallbacks(const std::filesystem::path &image_path)
{
    rclcpp::NodeOptions options;
    const std::string odom_topic = "/g1/test/nav_latency/odometry";
    options.parameter_overrides({
        rclcpp::Parameter("cloud_bridge.image_path", image_path.string()),
        rclcpp::Parameter("cloud_bridge.map_bounds_m", std::vector<double>{0, 1, 0, 1, -2, 2}),
        rclcpp::Parameter("cloud_bridge.odom_topic", odom_topic),
        rclcpp::Parameter("cloud_bridge.odom_timeout_s", 1.0),
    });
    auto node = std::make_shared<Component_Map_Bridge>(options);
    using Peer = MapBridgeOdometryTestPeer;
    Peer::cancelStaticTimer(*node);
    double height = 0.0;
    require(!Peer::reference(*node, height), "Uninitialized odometry was accepted");

    Peer::accept(*node, odometry(node->now().nanoseconds() - 2000000000LL, 9.0));
    require(!Peer::reference(*node, height), "Stale input was accepted");
    Peer::accept(*node, odometry(node->now().nanoseconds() - 800000000LL, 1.0));
    require(Peer::reference(*node, height) && height == 1.0, "Valid height was rejected");
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    require(!Peer::reference(*node, height), "Expired sampling time was hidden by recent receipt");

    auto valid = odometry(node->now().nanoseconds(), 2.0);
    Peer::accept(*node, valid);
    auto duplicate = std::make_shared<nav_msgs::msg::Odometry>(*valid);
    duplicate->pose.pose.position.z = 99.0;
    Peer::accept(*node, duplicate);
    require(Peer::reference(*node, height) && height == 2.0, "Duplicate changed the height snapshot");

    auto publisher_node = std::make_shared<rclcpp::Node>("g1_map_odom_test_publisher");
    auto publisher = publisher_node->create_publisher<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::SensorDataQoS().keep_last(1));
    const auto discovery_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (publisher->get_subscription_count() == 0 &&
           std::chrono::steady_clock::now() < discovery_deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    require(publisher->get_subscription_count() > 0, "Test publisher did not discover bridge");

    // 测试任务占用真实 SDF 回调组，新的里程计仍须由独立组接收。
    std::promise<void> entered;
    auto entered_future = entered.get_future();
    std::promise<void> release;
    auto release_future = release.get_future().share();
    std::atomic<bool> first{true};
    auto busy_map = node->create_wall_timer(
        std::chrono::milliseconds(1),
        [&] {
            if (first.exchange(false))
            {
                entered.set_value();
                release_future.wait_for(std::chrono::seconds(5));
            }
        }, Peer::mapGroup(*node));
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    std::thread worker([&] { executor.spin(); });
    const bool map_running = entered_future.wait_for(std::chrono::seconds(2)) ==
                             std::future_status::ready;
    bool received_during_map = false;
    if (map_running)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (std::chrono::steady_clock::now() < deadline)
        {
            publisher->publish(*odometry(node->now().nanoseconds(), 7.25));
            if (Peer::reference(*node, height) && height == 7.25)
            {
                received_during_map = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    release.set_value();
    busy_map->cancel();
    executor.cancel();
    worker.join();
    executor.remove_node(node);
    require(map_running, "Map callback group did not run test workload");
    require(received_during_map, "SDF callback group blocked incoming height odometry");
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    const auto image_path = std::filesystem::temp_directory_path() /
        ("g1_map_odom_test_" + std::to_string(getpid()) + ".pgm");
    int result = 0;
    try
    {
        require(cv::imwrite(image_path.string(), cv::Mat(2, 2, CV_8UC1, cv::Scalar(255))),
                "Failed to create temporary static map");
        checkOdometryCallbacks(image_path);
        std::cout << "Height timestamp and independent callback checks passed\n";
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
