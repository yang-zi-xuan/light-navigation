#include "point_lio_enhance/time_alignment.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>

#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace point_lio_enhance
{
namespace
{
constexpr int64_t kNanosPerSecond = 1000000000LL;
constexpr int64_t kNtpEpochSeconds = 2208988800LL;

// Python // 对负奇数向下取整，NTP 的有符号偏移中保持相同的纳秒舍入。
int64_t floorHalf(int64_t value)
{
    return value / 2 - (value < 0 && value % 2 != 0 ? 1 : 0);
}

uint32_t readBigEndian32(const uint8_t *bytes)
{
    return (static_cast<uint32_t>(bytes[0]) << 24) |
           (static_cast<uint32_t>(bytes[1]) << 16) |
           (static_cast<uint32_t>(bytes[2]) << 8) | bytes[3];
}

void writeBigEndian32(uint8_t *bytes, uint32_t value)
{
    bytes[0] = static_cast<uint8_t>(value >> 24);
    bytes[1] = static_cast<uint8_t>(value >> 16);
    bytes[2] = static_cast<uint8_t>(value >> 8);
    bytes[3] = static_cast<uint8_t>(value);
}

int64_t decodeNtpStamp(const uint8_t *bytes)
{
    const auto seconds = static_cast<int64_t>(readBigEndian32(bytes)) - kNtpEpochSeconds;
    const uint64_t fraction = readBigEndian32(bytes + 4);
    return seconds * kNanosPerSecond +
           static_cast<int64_t>(fraction * kNanosPerSecond / (uint64_t{1} << 32));
}

int64_t hostNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::system_clock::now().time_since_epoch()).count();
}

int64_t steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

class DatagramSocket
{
public:
    DatagramSocket() : descriptor_(::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0))
    {
        if (descriptor_ < 0)
            throw std::runtime_error(std::string("NTP socket failed: ") + std::strerror(errno));
    }
    ~DatagramSocket() { ::close(descriptor_); }
    DatagramSocket(const DatagramSocket &) = delete;
    DatagramSocket &operator=(const DatagramSocket &) = delete;
    int get() const { return descriptor_; }

private:
    int descriptor_;
};
}  // namespace

FixedClockMapping::FixedClockMapping(double max_offset_change_s)
{
    const double limit = max_offset_change_s * static_cast<double>(kNanosPerSecond);
    if (!std::isfinite(limit) || limit <= 0.0 ||
        limit >= static_cast<double>(std::numeric_limits<int64_t>::max()))
        throw std::invalid_argument("max_offset_change_s must be finite and positive");
    limit_ns_ = static_cast<int64_t>(limit);
}

void FixedClockMapping::update(const NtpSample &sample)
{
    if (!offset_ns_)
        offset_ns_ = sample.offset_ns;
    else if (std::abs(sample.offset_ns - *offset_ns_) > limit_ns_ + sample.rtt_ns / 2)
        fault_ = "NTP offset changed beyond session tolerance; restart required";

    if (last_sample_)
    {
        const int64_t wall = sample.host_ns - last_sample_->host_ns;
        const int64_t steady = sample.monotonic_ns - last_sample_->monotonic_ns;
        if (std::abs(wall - steady) > limit_ns_)
            fault_ = "Host clock step detected; restart required";
    }
    last_sample_ = sample;
    if (!last_host_clock_)
        last_host_clock_ = std::array<int64_t, 2>{{sample.host_ns, sample.monotonic_ns}};
}

void FixedClockMapping::reportHostClockStep()
{
    fault_ = "Host clock step detected during NTP query; restart required";
}

void FixedClockMapping::observeHostTime(int64_t host_ns, int64_t monotonic_ns)
{
    // 每个输入回调比较本机两种时钟的增量，不依赖之后还能收到 NTP 回包。
    if (last_host_clock_)
    {
        const int64_t wall = host_ns - (*last_host_clock_)[0];
        const int64_t steady = monotonic_ns - (*last_host_clock_)[1];
        if (std::abs(wall - steady) > limit_ns_)
            fault_ = "Host clock step detected between sensor callbacks; restart required";
    }
    last_host_clock_ = std::array<int64_t, 2>{{host_ns, monotonic_ns}};
}

int64_t FixedClockMapping::translate(std::size_t stream, int64_t original_ns)
{
    if (stream >= last_stamp_.size())
        throw std::invalid_argument("Unknown sensor stream index");
    if (!fault_.empty() || !offset_ns_)
        throw std::runtime_error(fault_.empty() ? "Waiting for NTP clock mapping" : fault_);
    if (original_ns <= 0)
        throw std::invalid_argument("Sensor stamp must be positive");

    const char *name = stream == 0 ? "cloud" : "imu";
    const auto previous = last_stamp_[stream];
    if (previous && original_ns < *previous)
    {
        fault_ = std::string("Sensor stamp regressed on ") + name + "; restart required";
        throw std::runtime_error(fault_);
    }
    if (previous && original_ns == *previous)
        throw std::runtime_error(std::string("Duplicate sensor stamp on ") + name);
    // ROS Time 输入与当前 NTP 偏移通常远低于此边界；拒绝整数溢出使错误保持可诊断。
    if ((*offset_ns_ < 0 && original_ns > std::numeric_limits<int64_t>::max() + *offset_ns_) ||
        (*offset_ns_ > 0 && original_ns < std::numeric_limits<int64_t>::min() + *offset_ns_))
        throw std::invalid_argument("Mapped sensor stamp overflows int64 nanoseconds");
    last_stamp_[stream] = original_ns;
    return original_ns - *offset_ns_;
}

namespace detail
{
NtpPacket makeNtpRequest(int64_t host_ns)
{
    const int64_t seconds = host_ns / kNanosPerSecond + kNtpEpochSeconds;
    const int64_t nanos = host_ns % kNanosPerSecond;
    if (seconds < 0 || seconds > std::numeric_limits<uint32_t>::max() || nanos < 0)
        throw std::invalid_argument("Host timestamp is outside supported NTP era");
    NtpPacket request{};
    request[0] = 0x23;
    writeBigEndian32(request.data() + 40, static_cast<uint32_t>(seconds));
    writeBigEndian32(request.data() + 44, static_cast<uint32_t>(
        static_cast<uint64_t>(nanos) * (uint64_t{1} << 32) / kNanosPerSecond));
    return request;
}

NtpSample decodeNtpReply(const NtpPacket &request, const uint8_t *response,
                         std::size_t response_size, int64_t t1, int64_t t4,
                         int64_t m1, int64_t m4)
{
    if (response_size < 48 || response == nullptr ||
        !std::equal(request.begin() + 40, request.end(), response + 24))
        throw std::runtime_error("NTP response length/originate timestamp mismatch");
    if ((response[0] >> 6) == 3 || (response[0] & 7) != 4 ||
        response[1] < 1 || response[1] > 15)
        throw std::runtime_error("NTP server reports unsynchronized/invalid response");
    if (std::abs((t4 - t1) - (m4 - m1)) > 5000000)
        throw HostClockStep("Host wall clock stepped during NTP query");

    const int64_t t2 = decodeNtpStamp(response + 32);
    const int64_t t3 = decodeNtpStamp(response + 40);
    const int64_t rtt = (t4 - t1) - (t3 - t2);
    if (rtt < -1000000 || rtt > 100000000)
        throw std::runtime_error("NTP roundtrip outside accepted -1 to 100 ms");
    return NtpSample{floorHalf((t2 - t1) + (t3 - t4)), std::max<int64_t>(0, rtt),
                     floorHalf(m1 + m4), floorHalf(t1 + t4),
                     static_cast<int64_t>(readBigEndian32(response + 8)) *
                         kNanosPerSecond / 65536};
}
}  // namespace detail

NtpSample queryNtp(const std::string &server, double timeout_s)
{
    if (server.empty() || !std::isfinite(timeout_s) || timeout_s <= 0.0 || timeout_s > 60.0)
        throw std::invalid_argument("NTP server and finite timeout within 0 to 60 s are required");
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo *addresses = nullptr;
    const int resolved = ::getaddrinfo(server.c_str(), "123", &hints, &addresses);
    if (resolved != 0)
        throw std::runtime_error(std::string("NTP address resolution failed: ") + gai_strerror(resolved));
    const std::unique_ptr<addrinfo, decltype(&freeaddrinfo)> address_guard(addresses, &freeaddrinfo);
    DatagramSocket socket;
    if (::connect(socket.get(), addresses->ai_addr, addresses->ai_addrlen) < 0)
        throw std::runtime_error(std::string("NTP connect failed: ") + std::strerror(errno));

    const int64_t t1 = hostNowNs();
    const int64_t m1 = steadyNowNs();
    const auto request = detail::makeNtpRequest(t1);
    if (::send(socket.get(), request.data(), request.size(), 0) != static_cast<ssize_t>(request.size()))
        throw std::runtime_error(std::string("NTP send failed: ") + std::strerror(errno));

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    std::array<uint8_t, 512> response{};
    for (;;)
    {
        const double remaining_ms = std::chrono::duration<double, std::milli>(
            deadline - std::chrono::steady_clock::now()).count();
        if (remaining_ms <= 0.0)
            throw std::runtime_error("NTP query timed out");
        pollfd waiter{socket.get(), POLLIN, 0};
        const int status = ::poll(&waiter, 1, static_cast<int>(std::ceil(remaining_ms)));
        if (status < 0 && errno == EINTR)
            continue;
        if (status < 0)
            throw std::runtime_error(std::string("NTP poll failed: ") + std::strerror(errno));
        if (status == 0)
            throw std::runtime_error("NTP query timed out");
        const auto received = ::recv(socket.get(), response.data(), response.size(), 0);
        const int64_t t4 = hostNowNs();
        const int64_t m4 = steadyNowNs();
        if (received < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
            continue;
        if (received < 0)
            throw std::runtime_error(std::string("NTP receive failed: ") + std::strerror(errno));
        return detail::decodeNtpReply(request, response.data(), static_cast<std::size_t>(received),
                                      t1, t4, m1, m4);
    }
}
}  // namespace point_lio_enhance
