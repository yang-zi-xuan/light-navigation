#include <rclcpp/rclcpp.hpp>
#include <rog_map/rog_map.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace rog_map
{
class Component_ROGMap : public rclcpp::Node
{
  public:
    Component_ROGMap(const rclcpp::NodeOptions &options) : Node("test_node", options)
    {
        RCLCPP_INFO(get_logger(), "Test node init start");
        // 组件容器拥有 Node；算法只在该组件生命周期内借用，不能再次接管 this。
        auto node_view = std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node *) {});
        rog_map_ = std::make_shared<ROGMap>(node_view);
    }

  private:
    ROGMap::Ptr rog_map_;
};
}

using namespace rog_map;
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::executors::MultiThreadedExecutor executor;

    // tbb::global_control tbb_gc(tbb::global_control::max_allowed_parallelism, 4);

    rclcpp::NodeOptions options;
    auto node = std::make_shared<Component_ROGMap>(options);

    executor.add_node(node);

    executor.spin();
    rclcpp::shutdown();
    return 0;
}

RCLCPP_COMPONENTS_REGISTER_NODE(rog_map::Component_ROGMap)
