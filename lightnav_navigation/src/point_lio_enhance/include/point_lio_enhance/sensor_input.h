#pragma once

#include "point_lio_enhance/time_alignment.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace point_lio_enhance
{

// 原始 G1 消息在 LIO 进程内做时间与单位转换，再同步调用已有输入回调。
// 两路订阅与 LIO 同属默认互斥回调组，保持原始队列的单线程访问约定。
class SensorInput
{
public:
    using CloudCallback = std::function<void(sensor_msgs::msg::PointCloud2::SharedPtr)>;
    using ImuCallback = std::function<void(sensor_msgs::msg::Imu::ConstSharedPtr)>;

    SensorInput(rclcpp::Node::SharedPtr node, CloudCallback cloud_callback, ImuCallback imu_callback);
    ~SensorInput();
    SensorInput(const SensorInput &) = delete;
    SensorInput &operator=(const SensorInput &) = delete;

private:
    using SteadyClock = std::chrono::steady_clock;
    struct StreamStatus
    {
        SteadyClock::time_point arrival{};
        std::string error;
        std::uint64_t forwarded_count = 0;
        std::optional<double> stamp_age_s;
        std::optional<double> stamp_age_max_s;
        double callback_max_ms = 0.0;
    };

    double positiveParameter(const std::string &name, double default_value);
    std::string stringParameter(const std::string &name, const std::string &default_value);
    bool boolParameter(const std::string &name, bool default_value);
    void ntpWorker();
    std::optional<builtin_interfaces::msg::Time> translateStamp(
        std::size_t stream, const builtin_interfaces::msg::Time &stamp, SteadyClock::time_point arrival);
    void finishCallback(std::size_t stream, SteadyClock::time_point begin, bool accepted);
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr &msg);
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr &msg);
    void publishStatus();

    rclcpp::Node::SharedPtr node_;
    CloudCallback cloud_callback_;
    ImuCallback imu_callback_;
    std::string ntp_server_;
    bool use_ntp_, publish_debug_;
    double ntp_period_s_, ntp_stale_s_, max_stamp_age_s_, input_timeout_s_, acceleration_scale_;
    std::mutex state_mutex_;
    FixedClockMapping mapping_;
    SteadyClock::time_point last_ntp_{};
    std::string ntp_error_ = "Waiting for NTP clock mapping";
    std::array<StreamStatus, 2> streams_;
    std::atomic<bool> stop_{false};
    std::mutex stop_mutex_;
    std::condition_variable stop_cv_;
    std::thread ntp_thread_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_debug_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_debug_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
    rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace point_lio_enhance
