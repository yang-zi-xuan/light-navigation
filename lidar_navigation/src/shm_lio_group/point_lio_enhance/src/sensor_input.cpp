// 原始传感器直接进入 LIO，固定时间映射和单位转换都在进程内完成。
#include "point_lio_enhance/sensor_input.h"
#include "point_lio_enhance/imu_conversion.hpp"

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace point_lio_enhance
{

SensorInput::SensorInput(rclcpp::Node::SharedPtr node, CloudCallback cloud_callback, ImuCallback imu_callback)
    : node_(std::move(node)), cloud_callback_(std::move(cloud_callback)), imu_callback_(std::move(imu_callback))
{
    if (!node_ || !cloud_callback_ || !imu_callback_)
        throw std::invalid_argument("SensorInput requires a node and both LIO callbacks");
    use_ntp_ = boolParameter("use_ntp", true);
    publish_debug_ = boolParameter("publish_debug", true);
    ntp_server_ = stringParameter("ntp_server", "");
    ntp_period_s_ = positiveParameter("ntp_period_s", 5.0);
    ntp_stale_s_ = positiveParameter("ntp_stale_s", 20.0);
    mapping_ = FixedClockMapping(positiveParameter("max_offset_change_s", 0.02));
    max_stamp_age_s_ = positiveParameter("max_stamp_age_s", 3.0);
    input_timeout_s_ = positiveParameter("input_timeout_s", 1.0);
    acceleration_scale_ = positiveParameter("acceleration_scale", 9.7947);
    if (use_ntp_ && ntp_server_.empty())
        throw std::invalid_argument("sensor_input.ntp_server must identify the lidar's clock reference");

    // common 输入参数已经由 LIO 的参数读取阶段声明，保持单一配置来源。
    const auto cloud_input = node_->get_parameter("common.lid_topic").as_string();
    const auto imu_input = node_->get_parameter("common.imu_topic").as_string();
    const auto cloud_output = stringParameter("cloud_output", "/g1/lidar/points");
    const auto imu_output = stringParameter("imu_output", "/g1/lidar/imu");
    const auto status_topic = stringParameter("status_topic", "/g1/sensors/status");
    const auto cloud_qos = rclcpp::QoS(5).best_effort().durability_volatile();
    const auto imu_qos = rclcpp::QoS(200).best_effort().durability_volatile();
    status_pub_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(status_topic, 10);

    // 两路与原有同步定时器共用默认互斥回调组，不改变原始 deque 的单线程访问约定。
    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_input, cloud_qos,
        [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) { cloudCallback(msg); });
    imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
        imu_input, imu_qos,
        [this](sensor_msgs::msg::Imu::SharedPtr msg) { imuCallback(msg); });
    if (publish_debug_)
    {
        cloud_debug_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(cloud_output, cloud_qos);
        imu_debug_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>(imu_output, imu_qos);
        // 比较实际解析后的话题名，覆盖 launch remap 或回放配置导致的输入输出同名。
        if (std::string(cloud_debug_pub_->get_topic_name()) == cloud_sub_->get_topic_name())
            cloud_debug_pub_.reset();
        if (std::string(imu_debug_pub_->get_topic_name()) == imu_sub_->get_topic_name())
            imu_debug_pub_.reset();
    }
    status_timer_ = node_->create_wall_timer(std::chrono::seconds(1), [this]() { publishStatus(); });
    if (use_ntp_)
        ntp_thread_ = std::thread([this]() { ntpWorker(); });
    else
    {
        // 已映射的录包使用零偏移，仍保留重复、回退与非法时间判断。
        last_ntp_ = SteadyClock::now();
        const auto steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(last_ntp_.time_since_epoch()).count();
        mapping_.update(NtpSample{0, 0, steady_ns, node_->now().nanoseconds(), 0});
        ntp_error_.clear();
    }
}

SensorInput::~SensorInput()
{
    // 所属 executor 应先停止。NTP 查询不操作 ROS，停止请求会唤醒其周期间隔等待。
    stop_.store(true);
    stop_cv_.notify_all();
    if (ntp_thread_.joinable())
        ntp_thread_.join();
}

double SensorInput::positiveParameter(const std::string &name, double value)
{
    const std::string key = "sensor_input." + name;
    if (!node_->has_parameter(key))
        node_->declare_parameter<double>(key, value);
    value = node_->get_parameter(key).as_double();
    if (!std::isfinite(value) || value <= 0.0)
        throw std::invalid_argument(key + " must be finite and positive");
    return value;
}

std::string SensorInput::stringParameter(const std::string &name, const std::string &value)
{
    const std::string key = "sensor_input." + name;
    if (!node_->has_parameter(key))
        node_->declare_parameter<std::string>(key, value);
    return node_->get_parameter(key).as_string();
}

bool SensorInput::boolParameter(const std::string &name, bool value)
{
    const std::string key = "sensor_input." + name;
    if (!node_->has_parameter(key))
        node_->declare_parameter<bool>(key, value);
    return node_->get_parameter(key).as_bool();
}

void SensorInput::ntpWorker()
{
    bool initial = true;
    while (!stop_.load())
    {
        try
        {
            // 初次三次查询选最短往返时延，与既有 Python 算法相同；查询不持共享锁。
            NtpSample best = queryNtp(ntp_server_);
            for (int i = 1; initial && i < 3 && !stop_.load(); ++i)
            {
                const NtpSample sample = queryNtp(ntp_server_);
                if (sample.rtt_ns < best.rtt_ns)
                    best = sample;
            }
            {
                std::lock_guard<std::mutex> guard(state_mutex_);
                mapping_.update(best);
                last_ntp_ = SteadyClock::now();
                ntp_error_.clear();
            }
            initial = false;
        }
        catch (const HostClockStep &error)
        {
            // 已确认的主机跳变立即终止这一映射会话；后续网络失联不能继续放行旧映射。
            std::lock_guard<std::mutex> guard(state_mutex_);
            mapping_.reportHostClockStep();
            ntp_error_ = error.what();
        }
        catch (const std::exception &error)
        {
            std::lock_guard<std::mutex> guard(state_mutex_);
            ntp_error_ = error.what();
        }
        std::unique_lock<std::mutex> guard(stop_mutex_);
        // A failed first request must not impose the five-second monitoring
        // period on startup. Once mapped, retain the configured cadence.
        const double retry_period = initial ? std::min(0.25, ntp_period_s_) : ntp_period_s_;
        stop_cv_.wait_for(guard, std::chrono::duration<double>(retry_period), [this]() { return stop_.load(); });
    }
}

std::optional<builtin_interfaces::msg::Time> SensorInput::translateStamp(
    std::size_t stream, const builtin_interfaces::msg::Time &stamp, SteadyClock::time_point arrival)
{
    const std::int64_t host_now = node_->now().nanoseconds();
    const std::int64_t steady_now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        SteadyClock::now().time_since_epoch()).count();
    const std::int64_t original = static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    std::lock_guard<std::mutex> guard(state_mutex_);
    auto &status = streams_[stream];
    status.arrival = arrival;
    try
    {
        if (use_ntp_)
            mapping_.observeHostTime(host_now, steady_now);
        if (!mapping_.ready())
            throw std::runtime_error(ntp_error_.empty() ? "Waiting for NTP clock mapping" : ntp_error_);
        if (stamp.nanosec >= 1000000000U)
            throw std::invalid_argument("Sensor stamp nanosecond field must be below 1e9");
        const std::int64_t mapped = mapping_.translate(stream, original);
        if (mapped <= 0 || mapped / 1000000000LL > std::numeric_limits<std::int32_t>::max())
            throw std::invalid_argument("Mapped sensor stamp is outside ROS Time range");
        const double residual = static_cast<double>(host_now - mapped) * 1e-9;
        status.stamp_age_s = residual;
        status.stamp_age_max_s = std::max(status.stamp_age_max_s.value_or(residual), residual);
        status.error = std::abs(residual) > max_stamp_age_s_ ?
            "Mapped stamp differs from host clock; shared sensor timing retained" : "";
        builtin_interfaces::msg::Time result;
        result.sec = static_cast<std::int32_t>(mapped / 1000000000LL);
        result.nanosec = static_cast<std::uint32_t>(mapped % 1000000000LL);
        return result;
    }
    catch (const std::exception &error)
    {
        status.error = error.what();
        return std::nullopt;
    }
}

void SensorInput::finishCallback(std::size_t stream, SteadyClock::time_point begin, bool accepted)
{
    const double elapsed_ms = std::chrono::duration<double, std::milli>(SteadyClock::now() - begin).count();
    std::lock_guard<std::mutex> guard(state_mutex_);
    auto &status = streams_[stream];
    status.callback_max_ms = std::max(status.callback_max_ms, elapsed_ms);
    if (accepted)
        ++status.forwarded_count;
}

void SensorInput::cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr &msg)
{
    const auto begin = SteadyClock::now();
    const auto mapped = translateStamp(0, msg->header.stamp, begin);
    if (mapped)
    {
        msg->header.stamp = *mapped;
        cloud_callback_(msg);
        // 定位接收先完成。调试输出只服务已有订阅者，LIO 不订阅本输出。
        if (rclcpp::ok() && cloud_debug_pub_ && cloud_debug_pub_->get_subscription_count() > 0)
            cloud_debug_pub_->publish(*msg);
    }
    finishCallback(0, begin, mapped.has_value());
}

void SensorInput::imuCallback(const sensor_msgs::msg::Imu::SharedPtr &msg)
{
    const auto begin = SteadyClock::now();
    const auto mapped = translateStamp(1, msg->header.stamp, begin);
    if (mapped)
    {
        msg->header.stamp = *mapped;
        convertImuToSi(*msg, acceleration_scale_);
        imu_callback_(msg);
        if (rclcpp::ok() && imu_debug_pub_ && imu_debug_pub_->get_subscription_count() > 0)
            imu_debug_pub_->publish(*msg);
    }
    finishCallback(1, begin, mapped.has_value());
}

void SensorInput::publishStatus()
{
    const auto steady_now = SteadyClock::now();
    std::array<StreamStatus, 2> streams;
    std::optional<NtpSample> sample;
    std::optional<std::int64_t> offset;
    std::string reason;
    double ntp_age;
    {
        // 只拷贝一致快照并清窗口统计，消息构造与 ROS 发布在锁外进行。
        std::lock_guard<std::mutex> guard(state_mutex_);
        reason = mapping_.fault();
        ntp_age = std::chrono::duration<double>(steady_now - last_ntp_).count();
        if (use_ntp_ && ntp_age > ntp_stale_s_ && reason.empty())
            reason = ntp_error_.empty() ? "NTP measurement expired" : ntp_error_;
        if (mapping_.ready())
            offset = mapping_.offsetNs();
        sample = mapping_.lastSample();
        streams = streams_;
        for (auto &status : streams_)
        {
            status.callback_max_ms = 0.0;
            status.stamp_age_max_s.reset();
        }
    }
    diagnostic_msgs::msg::DiagnosticStatus entry;
    entry.name = "g1_sensor_input";
    entry.hardware_id = "existing_mid360";
    auto add_value = [&entry](const std::string &key, const std::string &value)
    {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = value;
        entry.values.push_back(std::move(item));
    };
    add_value("ntp_enabled", use_ntp_ ? "true" : "false");
    add_value("clock_offset_ns", offset ? std::to_string(*offset) : "None");
    add_value("last_ntp_age_s", use_ntp_ ? std::to_string(ntp_age) : "0.0");
    if (sample)
    {
        add_value("offset_ns", std::to_string(sample->offset_ns));
        add_value("rtt_ns", std::to_string(sample->rtt_ns));
        add_value("monotonic_ns", std::to_string(sample->monotonic_ns));
        add_value("host_ns", std::to_string(sample->host_ns));
        add_value("root_dispersion_ns", std::to_string(sample->root_dispersion_ns));
    }
    const std::array<std::string, 2> names{{"cloud", "imu"}};
    for (std::size_t i = 0; i < streams.size(); ++i)
    {
        const auto &status = streams[i];
        const double age = std::chrono::duration<double>(steady_now - status.arrival).count();
        if (age > input_timeout_s_ && reason.empty())
            reason = "Input expired: " + names[i];
        if (reason.empty())
            reason = status.error;
        add_value(names[i] + "_arrival_age_s", std::to_string(age));
        add_value(names[i] + "_forwarded_count", std::to_string(status.forwarded_count));
        add_value(names[i] + "_stamp_age_s", status.stamp_age_s ? std::to_string(*status.stamp_age_s) : "None");
        add_value(names[i] + "_stamp_age_max_s", status.stamp_age_max_s ? std::to_string(*status.stamp_age_max_s) : "None");
        add_value(names[i] + "_callback_max_ms", std::to_string(status.callback_max_ms));
    }
    entry.level = reason.empty() ? diagnostic_msgs::msg::DiagnosticStatus::OK :
                                  diagnostic_msgs::msg::DiagnosticStatus::WARN;
    entry.message = reason.empty() ? "Direct sensor input; time mapped and IMU acceleration in SI units" : reason;
    diagnostic_msgs::msg::DiagnosticArray report;
    report.header.stamp = node_->now();
    report.status.push_back(std::move(entry));
    status_pub_->publish(report);
}

}  // namespace point_lio_enhance
