#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

namespace point_lio_enhance
{

struct NtpSample
{
    int64_t offset_ns;
    int64_t rtt_ns;
    int64_t monotonic_ns;
    int64_t host_ns;
    int64_t root_dispersion_ns;
};

// 查询期间检测到主机时钟跳变时，调用者必须立即使输入会话失效。
// 独立类型把该故障与可以沿用固定偏移的网络超时区分开。
class HostClockStep : public std::runtime_error
{
public:
    explicit HostClockStep(const std::string &message) : std::runtime_error(message) {}
};

// 两路传感器共享固定会话偏移。调用者在 update/translate/读取状态时持有同一短锁。
class FixedClockMapping
{
public:
    explicit FixedClockMapping(double max_offset_change_s = 0.02);
    void update(const NtpSample &sample);
    int64_t translate(std::size_t stream, int64_t original_ns);
    void reportHostClockStep();
    void observeHostTime(int64_t host_ns, int64_t monotonic_ns);

    bool ready() const { return offset_ns_.has_value(); }
    int64_t offsetNs() const { return offset_ns_.value(); }
    const std::string &fault() const { return fault_; }
    const std::optional<NtpSample> &lastSample() const { return last_sample_; }

private:
    int64_t limit_ns_;
    std::optional<int64_t> offset_ns_;
    std::optional<NtpSample> last_sample_;
    std::optional<std::array<int64_t, 2>> last_host_clock_;
    std::array<std::optional<int64_t>, 2> last_stamp_;
    std::string fault_;
};

// 只读 UDP/123 查询，不修改系统时钟。网络等待在调用者的 NTP 工作线程中执行。
NtpSample queryNtp(const std::string &server, double timeout_s = 1.0);

namespace detail
{
// 生产查询与离线测试共用同一 NTP 编解码和有效性判断。
using NtpPacket = std::array<uint8_t, 48>;
NtpPacket makeNtpRequest(int64_t host_ns);
NtpSample decodeNtpReply(const NtpPacket &request, const uint8_t *response,
                         std::size_t response_size, int64_t t1, int64_t t4,
                         int64_t m1, int64_t m4);
}  // namespace detail

}  // namespace point_lio_enhance
