// 调用实际同步和交接函数，检查调度频率、待消费槽及帧尾惯性样本的连续性。
#include "point_lio_enhance/li_initialization.h"
#include "point_lio_enhance/parameters.h"

#include <gtest/gtest.h>
#include <array>
#include <cstring>

std::shared_ptr<Preprocess> p_pre = std::make_shared<Preprocess>();
double last_timestamp_lidar = -1.0;
double last_timestamp_imu = -1.0;
double last_timestamp_vel = -1.0;
double vel_max_speed = 2.5;
double vel_max_input_var = 0.5;
double time_diff_lidar_to_imu = 0.0;
double imu_wait_timeout_s = 2.0;
std::string lidar_frame = "livox_frame";

namespace
{
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

sensor_msgs::msg::Imu::ConstSharedPtr imuAt(double timestamp)
{
    auto message = std::make_shared<sensor_msgs::msg::Imu>();
    message->header.stamp = get_ros_time(timestamp);
    return message;
}

geometry_msgs::msg::TwistStamped::ConstSharedPtr velocityAt(double timestamp)
{
    auto message = std::make_shared<geometry_msgs::msg::TwistStamped>();
    message->header.stamp = get_ros_time(timestamp);
    return message;
}

sensor_msgs::msg::PointCloud2::SharedPtr cloudAt(double timestamp, float duration_ms)
{
    auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
    cloud->header.stamp = get_ros_time(timestamp);
    cloud->header.frame_id = "livox_frame";
    cloud->height = cloud->width = 1;
    cloud->point_step = cloud->row_step = 20;
    cloud->data.resize(20);
    const std::array<std::string, 5> names{{"x", "y", "z", "intensity", "time"}};
    const std::array<float, 5> values{{1.0f, 0.0f, 0.0f, 1.0f, duration_ms * 1000000.0f}};
    for (std::size_t i = 0; i < names.size(); ++i)
    {
        sensor_msgs::msg::PointField field;
        field.name = names[i];
        field.offset = static_cast<uint32_t>(i * sizeof(float));
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        cloud->fields.push_back(field);
        std::memcpy(cloud->data.data() + field.offset, &values[i], sizeof(float));
    }
    return cloud;
}

MeasureGroup groupAt(double frame_start, float duration_ms = 100.0f)
{
    MeasureGroup group;
    PointType point{};
    point.x = 1.0f;
    point.curvature = duration_ms;
    group.lidar->push_back(point);
    group.lidar_update = true;
    group.lidar_beg_time = frame_start;
    group.lidar_last_time = frame_start + duration_ms / 1000.0;
    return group;
}

class SensorSyncTest : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        lidar_buffer.clear();
        time_buffer.clear();
        imu_deque.clear();
        vel_deque.clear();
        imu_wait_timeout_s = 2.0;
        last_timestamp_lidar = last_timestamp_imu = last_timestamp_vel = -1.0;
        p_pre = std::make_shared<Preprocess>();
    }

    void queueCloud(double timestamp, float duration_ms = 100.0f)
    {
        auto group = groupAt(timestamp, duration_ms);
        lidar_buffer.push_back(group.lidar);
        time_buffer.push_back(timestamp);
    }
};

TEST_F(SensorSyncTest, FrequentPollingDoesNotDropCloudBeforeElapsedDeadline)
{
    queueCloud(10.0);
    MeasureGroup pending;
    const auto original_cloud = lidar_buffer.front();
    const auto start = Clock::time_point{};
    ASSERT_FALSE(sync_packages(pending, start));
    for (int poll = 0; poll < 1000; ++poll)
        EXPECT_FALSE(sync_packages(pending, start + 20ms));
    ASSERT_TRUE(pending.lidar_update);
    EXPECT_EQ(pending.lidar, original_cloud);

    imu_deque.push_back(imuAt(10.025));
    imu_deque.push_back(imuAt(10.105));
    ASSERT_TRUE(sync_packages(pending, start + 1100ms));
    EXPECT_EQ(pending.lidar, original_cloud);
    ASSERT_EQ(pending.imu.size(), 1U);
    EXPECT_NEAR(get_time_sec(pending.imu.front()->header.stamp), 10.025, 1e-8);
    ASSERT_EQ(imu_deque.size(), 1U);
    EXPECT_NEAR(get_time_sec(imu_deque.front()->header.stamp), 10.105, 1e-8);
}

TEST_F(SensorSyncTest, TimeoutDropsOnlyCloudAndNextCloudGetsItsOwnDeadline)
{
    queueCloud(10.0);
    imu_deque.push_back(imuAt(10.025));
    MeasureGroup pending;
    const auto start = Clock::time_point{};
    ASSERT_FALSE(sync_packages(pending, start));
    EXPECT_FALSE(sync_packages(pending, start + 1999ms));
    EXPECT_TRUE(pending.lidar_update);
    EXPECT_FALSE(sync_packages(pending, start + 2000ms));
    EXPECT_FALSE(pending.lidar_update);
    ASSERT_EQ(imu_deque.size(), 1U);

    queueCloud(10.2);
    EXPECT_FALSE(sync_packages(pending, start + 2100ms));
    EXPECT_FALSE(sync_packages(pending, start + 3100ms));
    EXPECT_TRUE(pending.lidar_update);
    EXPECT_DOUBLE_EQ(pending.lidar_beg_time, 10.2);
}

TEST_F(SensorSyncTest, CloudCallbackKeepsOnlyLatestEndpoint)
{
    for (int frame = 0; frame < 24; ++frame)
    {
        livox_pcl_cbk(cloudAt(10.0 + frame * 0.01, 100.0f));
        ASSERT_EQ(lidar_buffer.size(), 1U);
        ASSERT_EQ(time_buffer.size(), 1U);
    }
    const auto longest_cloud = lidar_buffer.front();
    // header 更晚，过滤后的末点却更早，不能使输入槽的终点回退。
    livox_pcl_cbk(cloudAt(10.24, 50.0f));
    EXPECT_EQ(lidar_buffer.front(), longest_cloud);
    EXPECT_NEAR(time_buffer.front(), 10.23, 1e-8);
    livox_pcl_cbk(cloudAt(10.3, 100.0f));
    ASSERT_EQ(lidar_buffer.size(), 1U);
    EXPECT_NE(lidar_buffer.front(), longest_cloud);
    EXPECT_NEAR(time_buffer.front(), 10.3, 1e-8);
}

TEST_F(SensorSyncTest, BusyConsumerGetsNewestPendingCloudWithContinuousImuAndVelocity)
{
    auto consumer = groupAt(9.8);
    const auto active_cloud = consumer.lidar;
    const auto active_imu = imuAt(9.85);
    const auto active_velocity = velocityAt(9.875);
    consumer.imu.push_back(active_imu);
    consumer.vel.push_back(active_velocity);
    const std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> samples{
        imuAt(10.025), imuAt(10.095), imuAt(10.125), imuAt(10.195),
        imuAt(10.225), imuAt(10.295), imuAt(10.305)};
    const std::deque<geometry_msgs::msg::TwistStamped::ConstSharedPtr> velocities{
        velocityAt(10.03), velocityAt(10.13), velocityAt(10.23), velocityAt(10.33)};
    imu_deque = samples;
    vel_deque = velocities;
    queueCloud(10.0);
    MeasureGroup pending;
    ASSERT_TRUE(sync_packages(pending));
    ASSERT_EQ(pending.imu.size(), 2U);
    EXPECT_EQ(handoffMeasurements(pending, consumer), MeasurementHandoff::Waiting);

    queueCloud(10.1);
    queueCloud(10.2);
    const auto latest_cloud = lidar_buffer.back();
    ASSERT_TRUE(sync_packages(pending));
    EXPECT_EQ(pending.lidar, latest_cloud);
    EXPECT_DOUBLE_EQ(pending.lidar_beg_time, 10.2);
    EXPECT_TRUE(lidar_buffer.empty());
    ASSERT_EQ(pending.imu.size(), 6U);
    ASSERT_EQ(pending.vel.size(), 3U);
    for (std::size_t i = 0; i < pending.imu.size(); ++i)
        EXPECT_EQ(pending.imu[i], samples[i]);
    for (std::size_t i = 0; i < pending.vel.size(); ++i)
        EXPECT_EQ(pending.vel[i], velocities[i]);
    ASSERT_EQ(imu_deque.size(), 1U);
    ASSERT_EQ(vel_deque.size(), 1U);
    EXPECT_EQ(imu_deque.front(), samples.back());
    EXPECT_EQ(vel_deque.front(), velocities.back());
    EXPECT_EQ(handoffMeasurements(pending, consumer), MeasurementHandoff::Waiting);
    EXPECT_EQ(consumer.lidar, active_cloud);
    ASSERT_EQ(consumer.imu.size(), 1U);
    ASSERT_EQ(consumer.vel.size(), 1U);
    EXPECT_EQ(consumer.imu.front(), active_imu);
    EXPECT_EQ(consumer.vel.front(), active_velocity);

    finishMeasurementGroup(consumer);
    ASSERT_EQ(handoffMeasurements(pending, consumer), MeasurementHandoff::Ready);
    EXPECT_EQ(consumer.lidar, latest_cloud);
    ASSERT_EQ(consumer.imu.size(), 7U);
    ASSERT_EQ(consumer.vel.size(), 4U);
    EXPECT_EQ(consumer.imu.front(), active_imu);
    EXPECT_EQ(consumer.vel.front(), active_velocity);
    for (std::size_t i = 0; i < 6; ++i)
        EXPECT_EQ(consumer.imu[i + 1], samples[i]);
    for (std::size_t i = 0; i < 3; ++i)
        EXPECT_EQ(consumer.vel[i + 1], velocities[i]);
}

TEST_F(SensorSyncTest, LaterHeaderWithEarlierOrEqualEndpointDoesNotReplacePending)
{
    queueCloud(10.0, 187.5f);
    imu_deque.push_back(imuAt(10.025));
    imu_deque.push_back(imuAt(10.195));
    MeasureGroup pending;
    ASSERT_TRUE(sync_packages(pending));
    const auto original_cloud = pending.lidar;
    const auto original_imu = pending.imu.front();
    queueCloud(10.0625, 62.5f);
    queueCloud(10.125, 62.5f);
    ASSERT_TRUE(sync_packages(pending));
    EXPECT_EQ(pending.lidar, original_cloud);
    EXPECT_DOUBLE_EQ(pending.lidar_last_time, 10.1875);
    ASSERT_EQ(pending.imu.size(), 1U);
    EXPECT_EQ(pending.imu.front(), original_imu);
    EXPECT_TRUE(lidar_buffer.empty());
}

TEST_F(SensorSyncTest, UncoveredReplacementsKeepDeadlineAndPreviouslyAggregatedSamples)
{
    queueCloud(10.0);
    const auto first_imu = imuAt(10.025);
    const auto first_velocity = velocityAt(10.03);
    imu_deque.push_back(first_imu);
    imu_deque.push_back(imuAt(10.105));
    vel_deque.push_back(first_velocity);
    vel_deque.push_back(velocityAt(10.13));
    MeasureGroup pending;
    const auto start = Clock::time_point{};
    ASSERT_TRUE(sync_packages(pending, start));

    queueCloud(10.2);
    EXPECT_FALSE(sync_packages(pending, start + 100ms));
    queueCloud(10.3);
    EXPECT_FALSE(sync_packages(pending, start + 1100ms));
    EXPECT_FALSE(sync_packages(pending, start + 2100ms));
    EXPECT_FALSE(pending.lidar_update);
    ASSERT_EQ(pending.imu.size(), 1U);
    ASSERT_EQ(pending.vel.size(), 1U);
    EXPECT_EQ(pending.imu.front(), first_imu);
    EXPECT_EQ(pending.vel.front(), first_velocity);
    ASSERT_EQ(imu_deque.size(), 1U);
    ASSERT_EQ(vel_deque.size(), 1U);

    queueCloud(10.5);
    imu_deque.push_back(imuAt(10.205));
    imu_deque.push_back(imuAt(10.405));
    imu_deque.push_back(imuAt(10.605));
    EXPECT_TRUE(sync_packages(pending, start + 2200ms));
    ASSERT_EQ(pending.imu.size(), 4U);
    ASSERT_EQ(pending.vel.size(), 2U);
    EXPECT_EQ(pending.imu.front(), first_imu);
    EXPECT_EQ(pending.vel.front(), first_velocity);
    EXPECT_NEAR(get_time_sec(pending.imu.back()->header.stamp), 10.405, 1e-8);
}

TEST_F(SensorSyncTest, RawInputQueuesStopAtCapacityWithoutRemovingOldestSamples)
{
    rclcpp::init(0, nullptr);
    for (int i = 0; i < 4096; ++i)
    {
        imu_cbk(imuAt(10.0 + i * 0.005));
        vel_cbk(velocityAt(10.0 + i * 0.005));
    }
    EXPECT_TRUE(rclcpp::ok());
    EXPECT_EQ(imu_deque.size(), 4096U);
    EXPECT_EQ(vel_deque.size(), 4096U);
    const auto first_imu = imu_deque.front();
    const auto first_velocity = vel_deque.front();
    imu_cbk(imuAt(40.0));
    EXPECT_FALSE(rclcpp::ok());
    EXPECT_EQ(imu_deque.size(), 4096U);
    EXPECT_EQ(imu_deque.front(), first_imu);
    rclcpp::shutdown();

    rclcpp::init(0, nullptr);
    vel_cbk(velocityAt(40.0));
    EXPECT_FALSE(rclcpp::ok());
    EXPECT_EQ(vel_deque.size(), 4096U);
    EXPECT_EQ(vel_deque.front(), first_velocity);
    rclcpp::shutdown();
}

TEST_F(SensorSyncTest, BusyPendingCapacityStopsBeforeAnyPartialTransfer)
{
    for (bool velocity : {false, true})
    {
        MeasureGroup pending = groupAt(10.0);
        if (velocity)
        {
            pending.vel.resize(4096, velocityAt(10.025));
            vel_deque.push_back(velocityAt(10.105));
        }
        else
        {
            pending.imu.resize(4096, imuAt(10.025));
            imu_deque.push_back(imuAt(10.105));
        }
        const auto original_cloud = pending.lidar;
        rclcpp::init(0, nullptr);
        EXPECT_FALSE(sync_packages(pending));
        EXPECT_FALSE(rclcpp::ok());
        EXPECT_EQ(pending.lidar, original_cloud);
        EXPECT_EQ(velocity ? pending.vel.size() : pending.imu.size(), 4096U);
        EXPECT_EQ(velocity ? vel_deque.size() : imu_deque.size(), 1U);
        rclcpp::shutdown();
        imu_deque.clear();
        vel_deque.clear();
    }
}

TEST(SensorHandoff, PendingConsumerCannotBeOverwritten)
{
    auto consumer = groupAt(10.0);
    auto pending = groupAt(10.1);
    consumer.imu.push_back(imuAt(10.025));
    pending.imu.push_back(imuAt(10.125));
    const auto consumer_cloud = consumer.lidar;
    const auto pending_cloud = pending.lidar;
    EXPECT_EQ(handoffMeasurements(pending, consumer), MeasurementHandoff::Waiting);
    EXPECT_EQ(consumer.lidar, consumer_cloud);
    EXPECT_EQ(pending.lidar, pending_cloud);
    EXPECT_EQ(consumer.imu.size(), 1U);
    EXPECT_EQ(pending.imu.size(), 1U);
}

TEST(SensorHandoff, UnconsumedTailPrecedesNextScanImu)
{
    auto consumer = groupAt(10.0);
    consumer.imu.push_back(imuAt(10.025));
    consumer.imu.push_back(imuAt(10.095));
    // 空间采样后末点为 10.05，10.095 的 IMU 尚未被滤波消费。
    consumer.imu.pop_front();
    finishMeasurementGroup(consumer);
    ASSERT_FALSE(consumer.lidar_update);
    ASSERT_EQ(consumer.imu.size(), 1U);

    auto pending = groupAt(10.1);
    pending.imu.push_back(imuAt(10.105));
    pending.imu.push_back(imuAt(10.125));
    ASSERT_EQ(handoffMeasurements(pending, consumer), MeasurementHandoff::Ready);
    EXPECT_FALSE(pending.lidar_update);
    EXPECT_TRUE(pending.imu.empty());
    ASSERT_EQ(consumer.imu.size(), 3U);
    EXPECT_NEAR(get_time_sec(consumer.imu[0]->header.stamp), 10.095, 1e-8);
    EXPECT_NEAR(get_time_sec(consumer.imu[1]->header.stamp), 10.105, 1e-8);
    EXPECT_NEAR(get_time_sec(consumer.imu[2]->header.stamp), 10.125, 1e-8);
}

TEST(SensorHandoff, CroppedEmptyScanRetainsAllInertialSamples)
{
    auto consumer = groupAt(10.0);
    consumer.imu.push_back(imuAt(10.025));
    auto velocity = std::make_shared<geometry_msgs::msg::TwistStamped>();
    velocity->header.stamp = get_ros_time(10.03);
    consumer.vel.push_back(velocity);
    finishMeasurementGroup(consumer);
    auto pending = groupAt(10.1);
    pending.imu.push_back(imuAt(10.125));
    ASSERT_EQ(handoffMeasurements(pending, consumer), MeasurementHandoff::Ready);
    EXPECT_EQ(consumer.imu.size(), 2U);
    ASSERT_EQ(consumer.vel.size(), 1U);
    EXPECT_EQ(consumer.vel.front(), velocity);
    // 初始化分支已消耗统计样本，完整 clear 仍保持其原有语义。
    consumer.clear();
    EXPECT_TRUE(consumer.imu.empty());
    EXPECT_TRUE(consumer.vel.empty());
}

TEST(SensorHandoff, OverflowDoesNotDiscardOrPartiallyCommitSamples)
{
    MeasureGroup consumer;
    consumer.imu.push_back(imuAt(1.0));
    auto pending = groupAt(10.0);
    pending.imu.resize(4096, imuAt(10.025));
    const auto pending_cloud = pending.lidar;
    EXPECT_EQ(handoffMeasurements(pending, consumer), MeasurementHandoff::Overflow);
    EXPECT_FALSE(consumer.lidar_update);
    EXPECT_EQ(consumer.imu.size(), 1U);
    EXPECT_TRUE(pending.lidar_update);
    EXPECT_EQ(pending.lidar, pending_cloud);
    EXPECT_EQ(pending.imu.size(), 4096U);
}
} // namespace
