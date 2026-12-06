// 真实 ROS 订阅经过 SensorInput 后直接交给 LIO 回调；测试使用零时钟偏移，不连接 NTP。
#include "point_lio_enhance/sensor_input.h"

#include <gtest/gtest.h>
#include <sensor_msgs/msg/point_field.hpp>

#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace
{
using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;
using Imu = sensor_msgs::msg::Imu;

class SensorInputTest : public ::testing::Test
{
protected:
    // Foxy 随附的旧版 GTest 使用 TestCase 钩子，确保 executor 构造前已有 ROS context。
    static void SetUpTestCase()
    {
        // 独立于机上传感器和导航 domain，所有消息均由本测试进程产生。
        ::setenv("ROS_DOMAIN_ID", "194", 1);
        ::setenv("ROS_LOCALHOST_ONLY", "1", 1);
        rclcpp::init(0, nullptr);
    }

    static void TearDownTestCase() { rclcpp::shutdown(); }

    void createInput(bool debug_uses_input_topics)
    {
        const std::string prefix = std::string("/sensor_input_test/") +
            ::testing::UnitTest::GetInstance()->current_test_info()->name();
        cloud_input_ = prefix + "/raw_cloud";
        imu_input_ = prefix + "/raw_imu";
        cloud_output_ = debug_uses_input_topics ? cloud_input_ : prefix + "/debug_cloud";
        imu_output_ = debug_uses_input_topics ? imu_input_ : prefix + "/debug_imu";
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("sensor_input.use_ntp", false),
            rclcpp::Parameter("sensor_input.publish_debug", true),
            rclcpp::Parameter("sensor_input.acceleration_scale", 9.7947),
            rclcpp::Parameter("sensor_input.cloud_output", cloud_output_),
            rclcpp::Parameter("sensor_input.imu_output", imu_output_),
            rclcpp::Parameter("sensor_input.status_topic", prefix + "/status"),
        });
        owner_ = std::make_shared<rclcpp::Node>("sensor_input_owner", options);
        owner_->declare_parameter<std::string>("common.lid_topic", cloud_input_);
        owner_->declare_parameter<std::string>("common.imu_topic", imu_input_);
        input_ = std::make_unique<point_lio_enhance::SensorInput>(
            owner_,
            [this](Cloud::SharedPtr msg) { received_clouds_.push_back(*msg); },
            [this](Imu::ConstSharedPtr msg) { received_imus_.push_back(*msg); });
        source_ = std::make_shared<rclcpp::Node>("sensor_input_source");
        const auto qos = rclcpp::QoS(10).best_effort().durability_volatile();
        cloud_pub_ = source_->create_publisher<Cloud>(cloud_input_, qos);
        imu_pub_ = source_->create_publisher<Imu>(imu_input_, qos);
        if (!debug_uses_input_topics)
        {
            cloud_debug_sub_ = source_->create_subscription<Cloud>(
                cloud_output_, qos,
                [this](Cloud::SharedPtr msg) { debug_clouds_.push_back(*msg); });
            imu_debug_sub_ = source_->create_subscription<Imu>(
                imu_output_, qos,
                [this](Imu::SharedPtr msg) { debug_imus_.push_back(*msg); });
        }
        executor_.add_node(owner_);
        executor_.add_node(source_);
    }

    void TearDown() override
    {
        // 停止 executor 访问后才销毁 SensorInput，与生产节点资源释放顺序一致。
        executor_.cancel();
        if (owner_)
            executor_.remove_node(owner_);
        if (source_)
            executor_.remove_node(source_);
        input_.reset();
    }

    bool waitUntil(const std::function<bool()> &condition, std::chrono::milliseconds timeout = 3000ms)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (!condition() && std::chrono::steady_clock::now() < deadline)
        {
            executor_.spin_some(2ms);
            std::this_thread::sleep_for(2ms);
        }
        return condition();
    }

    Cloud cloudMessage() const
    {
        Cloud cloud;
        cloud.header.frame_id = "livox_frame";
        cloud.header.stamp = source_->now();
        cloud.height = 2;
        cloud.width = 2;
        const std::vector<std::string> names{"x", "y", "z", "intensity", "ring", "time"};
        const std::array<uint32_t, 6> offsets{{0, 4, 8, 12, 16, 18}};
        for (std::size_t i = 0; i < names.size(); ++i)
        {
            sensor_msgs::msg::PointField field;
            field.name = names[i];
            field.offset = offsets[i];
            field.datatype = i == 4 ? sensor_msgs::msg::PointField::UINT16 :
                                     sensor_msgs::msg::PointField::FLOAT32;
            field.count = 1;
            cloud.fields.push_back(field);
        }
        cloud.point_step = 22;
        cloud.row_step = cloud.width * cloud.point_step + 6;
        cloud.is_bigendian = true;
        cloud.is_dense = false;
        cloud.data.resize(cloud.height * cloud.row_step);
        for (std::size_t i = 0; i < cloud.data.size(); ++i)
            cloud.data[i] = static_cast<uint8_t>(i);
        return cloud;
    }

    Imu imuMessage() const
    {
        Imu imu;
        imu.header.frame_id = "livox_frame";
        imu.header.stamp = source_->now();
        imu.linear_acceleration.x = -0.25;
        imu.linear_acceleration.y = 0.5;
        imu.linear_acceleration.z = 1.0;
        imu.angular_velocity.x = 0.1;
        imu.angular_velocity.y = -0.2;
        imu.angular_velocity.z = 0.3;
        // 原始 G1 IMU 明确给出全零四元数，ROS 消息默认值可为 w=1。
        imu.orientation.x = imu.orientation.y = imu.orientation.z = imu.orientation.w = 0.0;
        imu.linear_acceleration_covariance = {{0.1, 0.02, 0.03, 0.04, 0.2, 0.05, 0.06, 0.07, 0.3}};
        imu.angular_velocity_covariance.fill(0.02);
        imu.orientation_covariance.fill(0.03);
        return imu;
    }

    rclcpp::executors::SingleThreadedExecutor executor_;
    rclcpp::Node::SharedPtr owner_, source_;
    std::unique_ptr<point_lio_enhance::SensorInput> input_;
    rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
    rclcpp::Publisher<Imu>::SharedPtr imu_pub_;
    rclcpp::Subscription<Cloud>::SharedPtr cloud_debug_sub_;
    rclcpp::Subscription<Imu>::SharedPtr imu_debug_sub_;
    std::vector<Cloud> received_clouds_, debug_clouds_;
    std::vector<Imu> received_imus_, debug_imus_;
    std::string cloud_input_, imu_input_, cloud_output_, imu_output_;
};

TEST_F(SensorInputTest, DeliversOriginalCloudAndSiImuDirectlyToLioCallbacks)
{
    createInput(false);
    ASSERT_TRUE(waitUntil([this]() {
        return cloud_pub_->get_subscription_count() == 1 && imu_pub_->get_subscription_count() == 1 &&
               owner_->count_subscribers(cloud_output_) == 1 && owner_->count_subscribers(imu_output_) == 1;
    }));
    const Cloud cloud = cloudMessage();
    const Imu imu = imuMessage();
    cloud_pub_->publish(cloud);
    imu_pub_->publish(imu);
    ASSERT_TRUE(waitUntil([this]() {
        return received_clouds_.size() == 1 && received_imus_.size() == 1 &&
               debug_clouds_.size() == 1 && debug_imus_.size() == 1;
    }));

    EXPECT_EQ(received_clouds_.front(), cloud);
    EXPECT_EQ(debug_clouds_.front(), cloud);
    const auto &converted = received_imus_.front();
    EXPECT_EQ(converted.header, imu.header);
    EXPECT_EQ(converted.orientation, imu.orientation);
    EXPECT_EQ(converted.angular_velocity, imu.angular_velocity);
    EXPECT_EQ(converted.angular_velocity_covariance, imu.angular_velocity_covariance);
    constexpr double scale = 9.7947;
    EXPECT_DOUBLE_EQ(converted.linear_acceleration.x, imu.linear_acceleration.x * scale);
    EXPECT_DOUBLE_EQ(converted.linear_acceleration.y, imu.linear_acceleration.y * scale);
    EXPECT_DOUBLE_EQ(converted.linear_acceleration.z, imu.linear_acceleration.z * scale);
    for (std::size_t i = 0; i < 9; ++i)
        EXPECT_DOUBLE_EQ(converted.linear_acceleration_covariance[i],
                         imu.linear_acceleration_covariance[i] * (scale * scale));
    EXPECT_DOUBLE_EQ(converted.orientation_covariance[0], -1.0);
    for (std::size_t i = 1; i < 9; ++i)
        EXPECT_DOUBLE_EQ(converted.orientation_covariance[i], imu.orientation_covariance[i]);
    EXPECT_EQ(debug_imus_.front(), converted);
}

TEST_F(SensorInputTest, DisablesDebugPublishersWhenResolvedOutputsEqualRawInputs)
{
    createInput(true);
    ASSERT_TRUE(waitUntil([this]() {
        return cloud_pub_->get_subscription_count() == 1 && imu_pub_->get_subscription_count() == 1 &&
               source_->count_publishers(cloud_input_) == 1 && source_->count_publishers(imu_input_) == 1;
    }));
    cloud_pub_->publish(cloudMessage());
    imu_pub_->publish(imuMessage());
    ASSERT_TRUE(waitUntil([this]() { return received_clouds_.size() == 1 && received_imus_.size() == 1; }));

    // 留出额外发现与回调时间，防止被立即释放的调试发布者被当作稳定反馈入口。
    const auto end = std::chrono::steady_clock::now() + 250ms;
    while (std::chrono::steady_clock::now() < end)
    {
        executor_.spin_some(2ms);
        std::this_thread::sleep_for(2ms);
    }
    EXPECT_EQ(source_->count_publishers(cloud_input_), 1U);
    EXPECT_EQ(source_->count_publishers(imu_input_), 1U);
    EXPECT_EQ(received_clouds_.size(), 1U);
    EXPECT_EQ(received_imus_.size(), 1U);
    const auto cloud_endpoints = source_->get_publishers_info_by_topic(cloud_input_);
    const auto imu_endpoints = source_->get_publishers_info_by_topic(imu_input_);
    ASSERT_EQ(cloud_endpoints.size(), 1U);
    ASSERT_EQ(imu_endpoints.size(), 1U);
    EXPECT_EQ(cloud_endpoints.front().node_name(), source_->get_name());
    EXPECT_EQ(imu_endpoints.front().node_name(), source_->get_name());
}
}  // namespace
