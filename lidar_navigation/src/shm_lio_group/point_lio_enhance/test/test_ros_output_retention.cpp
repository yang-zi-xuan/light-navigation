// 验证 RosOutput 的逐帧发布与累计消费边界，使用隔离 ROS domain 和少量合成点。
#include "point_lio_enhance/ros_output.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <fstream>
#include <limits>
#include <thread>
#include <unistd.h>

// RosOutput 沿用生产参数的 extern 接口；测试仅提供输出层读取的参数和恒等外参。
std::string world_frame = "retention_test_world";
std::string imu_frame = "g1_lio_imu";
std::string lidar_frame = "livox_frame";
std::string reference_frame = "g1_lidar_base";
std::string gravity_reference_frame = "g1_world_base";
std::string primary_pcl_topic = "/retention_test/cloud_registered";
std::string odom_topic = "/retention_test/odom_base";
std::string odom_imu_topic = "/retention_test/odom_imu";
std::string odom_lidar_topic = "/retention_test/odom_lidar";
std::string odom_gravity_aligned_topic = "/retention_test/odom_gravity_aligned";
std::string ros_output_log_file_path;
std::string map_file_path;
bool scan_pub_en = true;
bool accumulate_publish_en = false;
bool pcd_save_en = false;
bool pcd_auto_save = false;
bool ros_output_log_enable = false;
int pcd_save_interval = -1;
M3D Lidar_R_wrt_IMU = M3D::Identity();
V3D Lidar_T_wrt_IMU = V3D::Zero();
M3D IMU_R_wrt_Vehicle = M3D::Identity();
V3D IMU_T_wrt_Vehicle = V3D::Zero();
M3D Vehicle_R_wrt_IMU = M3D::Identity();
V3D Vehicle_T_wrt_IMU = V3D::Zero();

namespace
{
using CloudMessage = sensor_msgs::msg::PointCloud2;
using OdometryMessage = nav_msgs::msg::Odometry;
using namespace std::chrono_literals;

// IMU 躺卧且输出点有平移和旋转外参时，角速度须先到 world 才能补偿杆臂。
TEST(RosOdometryTwist, TiltedImuWithRotatedLeverArmUsesChildVelocity)
{
    nav_msgs::msg::Odometry input;
    const double half_pi = std::acos(-1.0) / 2.0;
    const Eigen::Quaterniond orientation(Eigen::AngleAxisd(half_pi, V3D::UnitY()));
    input.pose.pose.position.x = 4.0;
    input.pose.pose.position.y = 5.0;
    input.pose.pose.position.z = 6.0;
    input.pose.pose.orientation.w = orientation.w();
    input.pose.pose.orientation.x = orientation.x();
    input.pose.pose.orientation.y = orientation.y();
    input.pose.pose.orientation.z = orientation.z();
    input.twist.twist.linear.x = 1.0;
    input.twist.twist.linear.y = 2.0;
    input.twist.twist.linear.z = 3.0;
    input.twist.twist.angular.z = 2.0;
    const M3D child_rotation = Eigen::AngleAxisd(half_pi, V3D::UnitZ()).toRotationMatrix();
    const auto child = transform_odom_to_new_frame(input, child_rotation, V3D(0.0, 1.0, 0.0));
    EXPECT_NEAR(child.pose.pose.position.x, 4.0, 1e-10);
    EXPECT_NEAR(child.pose.pose.position.y, 6.0, 1e-10);
    EXPECT_NEAR(child.pose.pose.position.z, 6.0, 1e-10);
    EXPECT_NEAR(child.twist.twist.linear.x, 2.0, 1e-10);
    EXPECT_NEAR(child.twist.twist.linear.y, 5.0, 1e-10);
    EXPECT_NEAR(child.twist.twist.linear.z, 1.0, 1e-10);
    EXPECT_NEAR(child.twist.twist.angular.x, 0.0, 1e-10);
    EXPECT_NEAR(child.twist.twist.angular.y, 0.0, 1e-10);
    EXPECT_NEAR(child.twist.twist.angular.z, 2.0, 1e-10);
    // 原内部载体保留 world linear 与 IMU angular，其他发布口不会重复旋转。
    EXPECT_DOUBLE_EQ(input.twist.twist.linear.x, 1.0);
    const auto imu = transform_odom_to_new_frame(input, M3D::Identity(), V3D::Zero());
    EXPECT_NEAR(imu.twist.twist.linear.x, -3.0, 1e-10);
    EXPECT_NEAR(imu.twist.twist.linear.y, 2.0, 1e-10);
    EXPECT_NEAR(imu.twist.twist.linear.z, 1.0, 1e-10);
}

// 三轴不同的 world 先验不能被实际姿态再次旋转，也不继承输入中的占位协方差。
TEST(RosOdometryTwist, GravityAlignedVariancePriorStaysInWorldAxes)
{
    OdometryMessage input;
    const Eigen::Quaterniond rotation(Eigen::AngleAxisd(std::acos(-1.0) / 2.0, V3D::UnitZ()));
    input.pose.pose.orientation.z = rotation.z();
    input.pose.pose.orientation.w = rotation.w();
    input.pose.covariance.fill(8.0);
    input.twist.covariance.fill(9.0);
    const V3D position_variance(0.001, 0.002, 0.003);
    const V3D velocity_variance(0.004, 0.005, 0.006);
    const auto aligned = makeGravityAlignedOdometry(
        input, "g1_world_base", position_variance, velocity_variance);
    for (int row = 0; row < 6; ++row)
        for (int column = 0; column < 6; ++column)
        {
            EXPECT_DOUBLE_EQ(aligned.pose.covariance[row * 6 + column],
                             row == column && row < 3 ? position_variance(row) : 0.0);
            EXPECT_DOUBLE_EQ(aligned.twist.covariance[row * 6 + column],
                             row == column && row < 3 ? velocity_variance(row) : 0.0);
        }
}

// 为两个输入点集提供互不重叠的坐标，便于识别遗漏、重复与上一周期残留。
PointCloudXYZI::Ptr makePoints(std::initializer_list<float> coordinates)
{
    auto cloud = PointCloudXYZI::Ptr(new PointCloudXYZI());
    for (const float x : coordinates)
    {
        PointType point{};
        point.x = x;
        point.y = 2.0F;
        point.z = 1.0F;
        point.intensity = x;
        cloud->push_back(point);
    }
    return cloud;
}

// 累计发布会经过体素滤波，按坐标集合比较以忽略合法的输出排序变化。
std::vector<float> xCoordinates(const CloudMessage &message)
{
    pcl::PointCloud<pcl::PointXYZI> cloud;
    pcl::fromROSMsg(message, cloud);
    std::vector<float> result;
    for (const auto &point : cloud)
    {
        result.push_back(point.x);
    }
    std::sort(result.begin(), result.end());
    return result;
}

class RosOutputRetentionTest : public ::testing::Test
{
  protected:
    // 测试进程独占 domain 219，不连接默认机器人图。
    // Foxy 的 GTest 使用 TestCase 生命周期，在 fixture 成员 executor 构造前初始化 ROS。
    static void SetUpTestCase()
    {
        rclcpp::InitOptions options;
        setenv("ROS_DOMAIN_ID", "219", 1);
        rclcpp::init(0, nullptr, options);
    }

    static void TearDownTestCase()
    {
        rclcpp::shutdown();
    }

    void SetUp() override
    {
        scan_pub_en = true;
        accumulate_publish_en = false;
        pcd_save_en = false;
        pcd_auto_save = false;
        ros_output_log_enable = false;
        map_file_path = "/tmp/g1_ros_output_retention_" + std::to_string(getpid()) + ".pcd";
        ASSERT_FALSE(std::filesystem::exists(map_file_path));

        node_ = std::make_shared<rclcpp::Node>("ros_output_retention_test");
        output_.init(node_);
        primary_subscription_ =
            node_->create_subscription<CloudMessage>(primary_pcl_topic, rclcpp::SensorDataQoS(),
                                                     [this](CloudMessage::ConstSharedPtr message)
                                                     {
                                                         primary_messages_.push_back(*message);
                                                     });
        accumulated_subscription_ =
            node_->create_subscription<CloudMessage>("/cloud_accumulated", rclcpp::SensorDataQoS(),
                                                     [this](CloudMessage::ConstSharedPtr message)
                                                     {
                                                         accumulated_messages_.push_back(*message);
                                                     });
        vehicle_subscription_ =
            node_->create_subscription<OdometryMessage>(odom_topic, rclcpp::SensorDataQoS(),
                                                        [this](OdometryMessage::ConstSharedPtr message)
                                                        {
                                                            vehicle_messages_.push_back(*message);
                                                        });
        gravity_aligned_subscription_ =
            node_->create_subscription<OdometryMessage>(
                odom_gravity_aligned_topic, rclcpp::SensorDataQoS(),
                [this](OdometryMessage::ConstSharedPtr message)
                {
                    gravity_aligned_messages_.push_back(*message);
                });
        executor_.add_node(node_);
        ASSERT_TRUE(spinUntil(
            [this]()
            {
                return node_->count_subscribers(primary_pcl_topic) == 1 &&
                       node_->count_subscribers("/cloud_accumulated") == 1 &&
                       node_->count_subscribers(odom_topic) == 1 &&
                       node_->count_subscribers(odom_gravity_aligned_topic) == 1 &&
                       node_->count_publishers(odom_topic) == 1 &&
                       node_->count_publishers(odom_gravity_aligned_topic) == 1;
            }));
    }

    void TearDown() override
    {
        output_.shutdownRosInterfaces();
        if (node_)
        {
            executor_.remove_node(node_);
        }
        primary_subscription_.reset();
        accumulated_subscription_.reset();
        vehicle_subscription_.reset();
        gravity_aligned_subscription_.reset();
        node_.reset();
    }

    // 等待真实订阅回调，以消息结果检查输出，不读取 RosOutput 私有容器。
    bool spinUntil(const std::function<bool()> &condition,
                   std::chrono::milliseconds timeout = 2000ms)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline)
        {
            executor_.spin_some();
            if (condition())
            {
                return true;
            }
            std::this_thread::sleep_for(2ms);
        }
        return condition();
    }

    // 每帧含两个用于匹配的点与一个空间采样淘汰点，输出应保留这三个点。
    void publishFrame(float base_x, double timestamp)
    {
        output_.publishPrimaryPointcloud(makePoints({base_x, base_x + 1.0F}),
                                         makePoints({base_x + 2.0F}), timestamp);
    }

    void expectPcdDisabled()
    {
        EXPECT_EQ(output_.getPclWaitSaveSize(), 0U);
        auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
        auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
        output_.mapSaveCallback(request, response);
        EXPECT_FALSE(response->success);
        EXPECT_EQ(response->message, "Map save disabled or no points to save.");
        EXPECT_FALSE(std::filesystem::exists(map_file_path));
    }

    RosOutput output_;
    rclcpp::Node::SharedPtr node_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    rclcpp::Subscription<CloudMessage>::SharedPtr primary_subscription_;
    rclcpp::Subscription<CloudMessage>::SharedPtr accumulated_subscription_;
    rclcpp::Subscription<OdometryMessage>::SharedPtr vehicle_subscription_;
    rclcpp::Subscription<OdometryMessage>::SharedPtr gravity_aligned_subscription_;
    std::vector<CloudMessage> primary_messages_;
    std::vector<CloudMessage> accumulated_messages_;
    std::vector<OdometryMessage> vehicle_messages_;
    std::vector<OdometryMessage> gravity_aligned_messages_;
};

TEST_F(RosOutputRetentionTest, RollingPathRetainsRecentSamplesForLateAndReconnectingReaders)
{
    using Path = nav_msgs::msg::Path;
    const int limit = node_->get_parameter("publish.path_max_poses").as_int();
    ASSERT_EQ(limit, 600);
    auto send = [this](double stamp, double x) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = x;
        pose.orientation.w = 1;
        output_.publishPath(pose, stamp);
    };
    ASSERT_EQ(node_->count_subscribers("/path"), 0u);
    for (int n = 1; n < 2 * limit; ++n)
        send(n, n);

    Path::ConstSharedPtr message;
    auto subscribe = [&] {
        return node_->create_subscription<Path>("/path", rclcpp::SensorDataQoS(),
            [&](Path::ConstSharedPtr received) { message = received; });
    };
    auto reader = subscribe();
    ASSERT_TRUE(spinUntil([&] { return reader->get_publisher_count() > 0; }));
    send(2 * limit, 2 * limit);
    ASSERT_TRUE(spinUntil([&] { return static_cast<bool>(message); }));
    ASSERT_EQ(message->poses.size(), static_cast<size_t>(limit));
    EXPECT_EQ(message->header.frame_id, world_frame);
    EXPECT_EQ(message->header.stamp.sec, 2 * limit);
    for (int n = 0; n < limit; ++n)
    {
        const auto &entry = message->poses[n];
        EXPECT_EQ(entry.header.frame_id, world_frame);
        EXPECT_EQ(entry.header.stamp.sec, limit + 1 + n);
        EXPECT_EQ(entry.pose.position.x, limit + 1 + n);
    }
    reader.reset();
    ASSERT_TRUE(spinUntil([&] { return node_->count_subscribers("/path") == 0; }));
    send(2 * limit + 1, 0);
    reader = subscribe();
    ASSERT_TRUE(spinUntil([&] { return reader->get_publisher_count() > 0; }));
    message.reset();
    send(2 * limit + 1, -1);
    ASSERT_TRUE(spinUntil([&] { return static_cast<bool>(message); }));
    ASSERT_EQ(message->poses.size(), static_cast<size_t>(limit));
    EXPECT_EQ(message->poses.front().header.stamp.sec, limit + 2);
    EXPECT_EQ(message->poses.back().pose.position.x, -1);
    message.reset();
    send(1, 123);
    ASSERT_TRUE(spinUntil([&] { return static_cast<bool>(message); }));
    ASSERT_EQ(message->poses.size(), 1u);
    EXPECT_EQ(message->poses.front().pose.position.x, 123);
}

TEST_F(RosOutputRetentionTest, RollingPathLimitRejectsNonpositiveValues)
{
    for (const int limit : {-1, 0})
    {
        rclcpp::NodeOptions options;
        options.parameter_overrides({rclcpp::Parameter("publish.path_max_poses", limit)});
        auto invalid_node = std::make_shared<rclcpp::Node>("invalid_path_limit", options);
        RosOutput invalid_output;
        EXPECT_THROW(invalid_output.init(invalid_node), std::invalid_argument);
    }
}

// 固定朝向输出沿用 reference 的三维位置和 world 线速度，原六自由度输出继续随姿态变化。
TEST_F(RosOutputRetentionTest, GravityAlignedOdometryKeepsIdentityThroughTiltLyingAndYaw)
{
    const double half_pi = std::acos(-1.0) / 2.0;
    const std::array<Eigen::Quaterniond, 3> orientations = {
        Eigen::Quaterniond(Eigen::AngleAxisd(0.45, V3D::UnitX()) *
                           Eigen::AngleAxisd(-0.35, V3D::UnitY())),
        Eigen::Quaterniond(Eigen::AngleAxisd(half_pi, V3D::UnitX())),
        Eigen::Quaterniond(Eigen::AngleAxisd(1.2, V3D::UnitZ()))};
    const std::array<V3D, 3> positions = {
        V3D(-1.0, 0.5, 0.0), V3D(0.2, -0.25, 0.7), V3D(2.0, 1.0, 1.4)};
    const std::array<V3D, 3> world_velocities = {
        V3D(0.1, -0.2, 0.3), V3D(-0.4, 0.5, -0.6), V3D(0.7, 0.8, 0.9)};

    for (std::size_t frame = 0; frame < orientations.size(); ++frame)
    {
        SCOPED_TRACE(::testing::Message() << "frame=" << frame);
        OdometryMessage input;
        const auto &orientation = orientations[frame];
        const auto &position = positions[frame];
        const auto &world_velocity = world_velocities[frame];
        input.pose.pose.position.x = position.x();
        input.pose.pose.position.y = position.y();
        input.pose.pose.position.z = position.z();
        input.pose.pose.orientation.w = orientation.w();
        input.pose.pose.orientation.x = orientation.x();
        input.pose.pose.orientation.y = orientation.y();
        input.pose.pose.orientation.z = orientation.z();
        // publishVehicleOdom 的内部输入使用 world linear 和 IMU angular。
        input.twist.twist.linear.x = world_velocity.x();
        input.twist.twist.linear.y = world_velocity.y();
        input.twist.twist.linear.z = world_velocity.z();
        input.twist.twist.angular.x = 0.1;
        input.twist.twist.angular.y = -0.2;
        input.twist.twist.angular.z = 0.3;

        output_.publishVehicleOdom(input, 3000.125 + frame);
        const std::size_t expected_count = frame + 1;
        ASSERT_TRUE(spinUntil(
            [this, expected_count]()
            {
                return vehicle_messages_.size() >= expected_count &&
                       gravity_aligned_messages_.size() >= expected_count;
            }));
        ASSERT_EQ(vehicle_messages_.size(), expected_count);
        ASSERT_EQ(gravity_aligned_messages_.size(), expected_count);
        const auto &vehicle = vehicle_messages_.back();
        const auto &aligned = gravity_aligned_messages_.back();

        EXPECT_EQ(vehicle.header.frame_id, world_frame);
        EXPECT_EQ(vehicle.child_frame_id, reference_frame);
        EXPECT_EQ(aligned.header.frame_id, world_frame);
        EXPECT_EQ(aligned.child_frame_id, gravity_reference_frame);
        EXPECT_EQ(vehicle.header.stamp.sec, 3000 + static_cast<int>(frame));
        EXPECT_EQ(vehicle.header.stamp.nanosec, 125000000U);
        EXPECT_EQ(aligned.header.stamp.sec, vehicle.header.stamp.sec);
        EXPECT_EQ(aligned.header.stamp.nanosec, vehicle.header.stamp.nanosec);

        const V3D vehicle_position(vehicle.pose.pose.position.x, vehicle.pose.pose.position.y,
                                  vehicle.pose.pose.position.z);
        const V3D aligned_position(aligned.pose.pose.position.x, aligned.pose.pose.position.y,
                                  aligned.pose.pose.position.z);
        EXPECT_TRUE(vehicle_position.isApprox(position, 1e-10));
        EXPECT_TRUE(aligned_position.isApprox(position, 1e-10));
        const Eigen::Quaterniond vehicle_orientation(
            vehicle.pose.pose.orientation.w, vehicle.pose.pose.orientation.x,
            vehicle.pose.pose.orientation.y, vehicle.pose.pose.orientation.z);
        EXPECT_TRUE(vehicle_orientation.toRotationMatrix().isApprox(
            orientation.toRotationMatrix(), 1e-10));
        EXPECT_DOUBLE_EQ(aligned.pose.pose.orientation.w, 1.0);
        EXPECT_DOUBLE_EQ(aligned.pose.pose.orientation.x, 0.0);
        EXPECT_DOUBLE_EQ(aligned.pose.pose.orientation.y, 0.0);
        EXPECT_DOUBLE_EQ(aligned.pose.pose.orientation.z, 0.0);

        const V3D aligned_velocity(aligned.twist.twist.linear.x, aligned.twist.twist.linear.y,
                                  aligned.twist.twist.linear.z);
        const V3D vehicle_velocity(vehicle.twist.twist.linear.x, vehicle.twist.twist.linear.y,
                                  vehicle.twist.twist.linear.z);
        EXPECT_TRUE(aligned_velocity.isApprox(world_velocity, 1e-10));
        EXPECT_TRUE((orientation * vehicle_velocity).isApprox(world_velocity, 1e-10));
        EXPECT_DOUBLE_EQ(aligned.twist.twist.angular.x, 0.0);
        EXPECT_DOUBLE_EQ(aligned.twist.twist.angular.y, 0.0);
        EXPECT_DOUBLE_EQ(aligned.twist.twist.angular.z, 0.0);
        for (int row = 0; row < 6; ++row)
            for (int column = 0; column < 6; ++column)
            {
                const double expected = row == column && row < 3 ? 0.0001 : 0.0;
                EXPECT_DOUBLE_EQ(aligned.pose.covariance[row * 6 + column], expected);
                EXPECT_DOUBLE_EQ(aligned.twist.covariance[row * 6 + column], expected);
                EXPECT_DOUBLE_EQ(vehicle.pose.covariance[row * 6 + column], 0.0);
                EXPECT_DOUBLE_EQ(vehicle.twist.covariance[row * 6 + column], 0.0);
            }
    }
}

TEST_F(RosOutputRetentionTest, InvalidWorldVariancePriorIsRejectedBeforePublishing)
{
    const std::vector<std::vector<double>> invalid_values = {
        {}, {0.0001, 0.0001}, {0.0, 0.0001, 0.0001}, {-0.0001, 0.0001, 0.0001},
        {std::numeric_limits<double>::infinity(), 0.0001, 0.0001},
        {std::numeric_limits<double>::quiet_NaN(), 0.0001, 0.0001}};
    for (const auto *name : {"ros_output.gravity_aligned_position_variance",
                             "ros_output.gravity_aligned_linear_velocity_variance"})
        for (const auto &values : invalid_values)
        {
            rclcpp::NodeOptions options;
            options.parameter_overrides({rclcpp::Parameter(name, values)});
            auto invalid_node = std::make_shared<rclcpp::Node>("invalid_variance_test", options);
            RosOutput invalid_output;
            EXPECT_THROW(invalid_output.init(invalid_node), std::invalid_argument);
        }
}

TEST_F(RosOutputRetentionTest, InvalidCsvSamplingRateIsRejectedBeforePublishing)
{
    for (const double rate : {0.0, -1.0, 1e10, std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::quiet_NaN()})
    {
        rclcpp::NodeOptions options;
        options.parameter_overrides({rclcpp::Parameter("ros_output.log_rate_hz", rate)});
        auto invalid_node = std::make_shared<rclcpp::Node>("invalid_csv_rate_test", options);
        RosOutput invalid_output;
        EXPECT_THROW(invalid_output.init(invalid_node), std::invalid_argument);
    }
}

// 高频话题保留每次真实输入，三个文件各自每个 0.2 s 时隙选择一个样本。
TEST_F(RosOutputRetentionTest, CsvSamplingKeepsFiveHzPhaseWithoutThrottlingOdometry)
{
    const auto directory = std::filesystem::path("/tmp") /
        ("g1_csv_phase_" + std::to_string(getpid()));
    ASSERT_FALSE(std::filesystem::exists(directory));
    const auto info_path = directory / "session/info.csv";
    const auto state_path = directory / "session/state.csv";
    const auto odom_path = directory / "session/odom.csv";
    output_.initLogFiles(info_path.string(), state_path.string(), odom_path.string());
    const std::vector<double> times{1.0, 1.101, 1.201, 1.299, 1.401, 1.499, 1.601};
    for (std::size_t index = 0; index < times.size(); ++index)
    {
        point_lio_enhance::msg::LioInfo info;
        point_lio_enhance::msg::LioState state;
        info.header.stamp = state.header.stamp = get_ros_time(times[index]);
        output_.publishLioInfo(info);
        output_.publishLioState(state);
        nav_msgs::msg::Odometry odom;
        odom.pose.pose.orientation.w = 1.0;
        output_.publishVehicleOdom(odom, times[index]);
        ASSERT_TRUE(spinUntil([this, index]() { return vehicle_messages_.size() >= index + 1; }));
    }
    EXPECT_EQ(vehicle_messages_.size(), times.size());
    output_.shutdownRosInterfaces();
    for (const auto &path : {info_path, state_path, odom_path})
    {
        std::ifstream input(path);
        std::string line;
        int rows = -1; // 表头不计为数据。
        while (std::getline(input, line)) ++rows;
        EXPECT_EQ(rows, 4) << path.string();
    }
    std::filesystem::remove_all(directory);
}

TEST_F(RosOutputRetentionTest, CsvSamplingSkipsDuplicatesAndMissingSlotsAndResetsOnRewind)
{
    const auto directory = std::filesystem::path("/tmp") /
        ("g1_csv_rewind_" + std::to_string(getpid()));
    ASSERT_FALSE(std::filesystem::exists(directory));
    const auto info_path = directory / "session/info.csv";
    const auto state_path = directory / "session/state.csv";
    const auto odom_path = directory / "session/odom.csv";
    output_.initLogFiles(info_path.string(), state_path.string(), odom_path.string());
    for (const double time : {1.0, 1.0, 1.1, 1.201, 5.001, 5.001, 4.001, 4.001, 4.101, 4.202})
    {
        point_lio_enhance::msg::LioInfo info;
        point_lio_enhance::msg::LioState state;
        info.header.stamp = state.header.stamp = get_ros_time(time);
        output_.publishLioInfo(info);
        output_.publishLioState(state);
        nav_msgs::msg::Odometry odom;
        odom.pose.pose.orientation.w = 1.0;
        output_.publishVehicleOdom(odom, time);
    }
    output_.shutdownRosInterfaces();
    for (const auto &path : {info_path, state_path, odom_path})
    {
        std::ifstream input(path);
        std::string line;
        int rows = -1;
        while (std::getline(input, line)) ++rows;
        EXPECT_EQ(rows, 5) << path.string();
    }
    std::filesystem::remove_all(directory);
}

TEST_F(RosOutputRetentionTest, CsvSessionCapacityStopsFilesAndKeepsPublishing)
{
    const auto directory = std::filesystem::path("/tmp") /
        ("g1_csv_capacity_" + std::to_string(getpid()));
    ASSERT_FALSE(std::filesystem::exists(directory));
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("ros_output.log_max_session_mb", 0.0025)});
    auto limited_node = std::make_shared<rclcpp::Node>("csv_capacity_test", options);
    RosOutput limited;
    limited.init(limited_node);
    const auto info_path = directory / "session/info.csv";
    const auto state_path = directory / "session/state.csv";
    const auto odom_path = directory / "session/odom.csv";
    limited.initLogFiles(info_path.string(), state_path.string(), odom_path.string());
    for (int sample = 0; sample < 100; ++sample)
    {
        point_lio_enhance::msg::LioState state;
        state.header.stamp = get_ros_time(1.0 + sample);
        limited.publishLioState(state);
    }
    const auto size_after_cap = std::filesystem::file_size(state_path);
    point_lio_enhance::msg::LioState final_state;
    final_state.header.stamp = get_ros_time(200.0);
    limited.publishLioState(final_state);
    EXPECT_EQ(std::filesystem::file_size(state_path), size_after_cap);
    const auto total = std::filesystem::file_size(info_path) + size_after_cap +
        std::filesystem::file_size(odom_path);
    EXPECT_GE(total, 0.0025 * 1024 * 1024);
    EXPECT_LT(total, 0.0025 * 1024 * 1024 + 1024); // 最多一行。
    nav_msgs::msg::Odometry odom;
    odom.pose.pose.orientation.w = 1.0;
    limited.publishVehicleOdom(odom, 201.0);
    ASSERT_TRUE(spinUntil([this]() { return !vehicle_messages_.empty(); }));
    limited.shutdownRosInterfaces();
    std::filesystem::remove_all(directory);
}

TEST_F(RosOutputRetentionTest, CsvTotalCapacityRetainsExistingFilesAndRefusesNewLogs)
{
    const auto directory = std::filesystem::path("/tmp") /
        ("g1_csv_total_" + std::to_string(getpid()));
    ASSERT_FALSE(std::filesystem::exists(directory));
    std::filesystem::create_directories(directory);
    const auto history = directory / "old.csv";
    { std::ofstream file(history); file << std::string(4096, 'a'); }
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("ros_output.log_max_total_mb", 0.002)});
    auto limited_node = std::make_shared<rclcpp::Node>("csv_total_capacity_test", options);
    RosOutput limited;
    limited.init(limited_node);
    const auto info = directory / "new/info.csv";
    limited.initLogFiles(info.string(), (directory / "new/state.csv").string(),
                         (directory / "new/odom.csv").string());
    EXPECT_FALSE(std::filesystem::exists(info));
    EXPECT_EQ(std::filesystem::file_size(history), 4096U);
    limited.shutdownRosInterfaces();
    std::filesystem::remove_all(directory);
}

TEST_F(RosOutputRetentionTest, DisabledAccumulationKeepsOnlyPerFrameOutput)
{
    for (int frame = 1; frame <= 3; ++frame)
    {
        publishFrame(static_cast<float>(frame * 10), 1000.0 + frame);
        ASSERT_TRUE(spinUntil(
            [this, frame]()
            {
                return primary_messages_.size() == frame;
            }));
        const auto &message = primary_messages_.back();
        EXPECT_EQ(message.header.frame_id, world_frame);
        EXPECT_EQ(message.header.stamp.sec, 1000 + frame);
        EXPECT_EQ(message.header.stamp.nanosec, 0U);
        EXPECT_EQ(xCoordinates(message), (std::vector<float>{static_cast<float>(frame * 10),
                                                             static_cast<float>(frame * 10 + 1),
                                                             static_cast<float>(frame * 10 + 2)}));
    }

    // 重新开启消费但不送新帧，旧实现会暴露禁用期间偷偷累积的历史点。
    accumulate_publish_en = true;
    output_.publishAccumulatedMap(0.01F);
    EXPECT_FALSE(spinUntil(
        [this]()
        {
            return !accumulated_messages_.empty();
        },
        150ms));
    expectPcdDisabled();
}

TEST_F(RosOutputRetentionTest, EnabledAccumulationPublishesOnlyTheCurrentBatch)
{
    accumulate_publish_en = true;
    publishFrame(10.0F, 2001.0);
    ASSERT_TRUE(spinUntil(
        [this]()
        {
            return primary_messages_.size() == 1;
        }));
    publishFrame(20.0F, 2002.0);
    ASSERT_TRUE(spinUntil(
        [this]()
        {
            return primary_messages_.size() == 2;
        }));

    output_.publishAccumulatedMap(0.01F);
    ASSERT_TRUE(spinUntil(
        [this]()
        {
            return accumulated_messages_.size() == 1;
        }));
    EXPECT_EQ(xCoordinates(accumulated_messages_.back()),
              (std::vector<float>{10.0F, 11.0F, 12.0F, 20.0F, 21.0F, 22.0F}));
    EXPECT_EQ(accumulated_messages_.back().header.frame_id, world_frame);
    EXPECT_EQ(accumulated_messages_.back().header.stamp.sec, 2002);

    output_.publishAccumulatedMap(0.01F);
    EXPECT_FALSE(spinUntil(
        [this]()
        {
            return accumulated_messages_.size() > 1;
        },
        150ms));

    publishFrame(30.0F, 2004.0);
    ASSERT_TRUE(spinUntil(
        [this]()
        {
            return primary_messages_.size() == 3;
        }));
    output_.publishAccumulatedMap(0.01F);
    ASSERT_TRUE(spinUntil(
        [this]()
        {
            return accumulated_messages_.size() == 2;
        }));
    EXPECT_EQ(xCoordinates(accumulated_messages_.back()),
              (std::vector<float>{30.0F, 31.0F, 32.0F}));
    expectPcdDisabled();
}
} // namespace
