#include "point_lio_enhance/time_alignment.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <limits>
#include <stdexcept>

namespace
{
using point_lio_enhance::FixedClockMapping;
using point_lio_enhance::NtpSample;
using point_lio_enhance::detail::NtpPacket;

NtpSample sample(int64_t offset = -925000000000LL, int64_t elapsed = 0)
{
    return {offset, 1000000, 10000000000LL + elapsed, 2000000000000LL + elapsed, 0};
}

struct ReplyFixture
{
    int64_t t1 = 1700000000000000000LL;
    int64_t t4 = t1 + 20000000;
    int64_t m1 = 10000000000LL;
    int64_t m4 = m1 + 20000000;
    NtpPacket request = point_lio_enhance::detail::makeNtpRequest(t1);
    NtpPacket reply{};

    ReplyFixture()
    {
        reply[0] = 0x24;
        reply[1] = 2;
        std::copy(request.begin() + 40, request.end(), reply.begin() + 24);
        setServerStamps(t1 - 925000000000LL, t1 - 925000000000LL);
    }

    void setServerStamps(int64_t t2, int64_t t3)
    {
        const auto receive = point_lio_enhance::detail::makeNtpRequest(t2);
        const auto transmit = point_lio_enhance::detail::makeNtpRequest(t3);
        std::copy(receive.begin() + 40, receive.end(), reply.begin() + 32);
        std::copy(transmit.begin() + 40, transmit.end(), reply.begin() + 40);
    }

    NtpSample decode(std::size_t bytes = 48) const
    {
        return point_lio_enhance::detail::decodeNtpReply(request, reply.data(), bytes,
                                                        t1, t4, m1, m4);
    }
};
}  // namespace

TEST(FixedClockMapping, WaitsForFirstNtpSample)
{
    FixedClockMapping clock;
    EXPECT_FALSE(clock.ready());
    EXPECT_FALSE(clock.lastSample());
    EXPECT_THROW(clock.translate(0, 100), std::runtime_error);
}

TEST(FixedClockMapping, PreservesRelativeSensorTimeAndFrozenOffset)
{
    FixedClockMapping clock;
    clock.update(sample());
    ASSERT_TRUE(clock.ready());
    EXPECT_EQ(clock.offsetNs(), -925000000000LL);
    const auto cloud = clock.translate(0, 1000000000000LL);
    EXPECT_EQ(cloud, 1925000000000LL);
    EXPECT_EQ(clock.translate(1, 1000005000000LL) - cloud, 5000000);
    clock.update(sample(-925001000000LL, 5000000000LL));
    EXPECT_EQ(clock.translate(0, 1000100000000LL) - cloud, 100000000);
    EXPECT_EQ(clock.offsetNs(), -925000000000LL);
    EXPECT_EQ(clock.lastSample()->offset_ns, -925001000000LL);
}

TEST(FixedClockMapping, SensorRegressionLatchesAcrossBothStreams)
{
    FixedClockMapping clock;
    clock.update(sample());
    clock.translate(0, 100);
    EXPECT_THROW(clock.translate(0, 99), std::runtime_error);
    EXPECT_NE(clock.fault().find("regressed on cloud"), std::string::npos);
    EXPECT_THROW(clock.translate(1, 101), std::runtime_error);
    clock.update(sample(-925000000000LL, 5000000000LL));
    EXPECT_THROW(clock.translate(0, 200), std::runtime_error);
}

TEST(FixedClockMapping, DuplicateRejectsOnlyThatSample)
{
    FixedClockMapping clock;
    clock.update(sample());
    clock.translate(0, 100);
    EXPECT_THROW(clock.translate(0, 100), std::runtime_error);
    EXPECT_TRUE(clock.fault().empty());
    EXPECT_EQ(clock.translate(1, 100), 925000000100LL);
    EXPECT_EQ(clock.translate(0, 101), 925000000101LL);
}

TEST(FixedClockMapping, DetectsNtpOffsetAndHostClockSteps)
{
    FixedClockMapping offset_clock;
    offset_clock.update(sample());
    offset_clock.update(sample(-926000000000LL, 5000000000LL));
    EXPECT_NE(offset_clock.fault().find("offset changed"), std::string::npos);
    EXPECT_THROW(offset_clock.translate(1, 100), std::runtime_error);

    FixedClockMapping host_clock;
    host_clock.update(sample());
    auto stepped = sample(-925000000000LL, 5000000000LL);
    stepped.host_ns += 1000000000;
    host_clock.update(stepped);
    EXPECT_NE(host_clock.fault().find("Host clock step"), std::string::npos);
    EXPECT_THROW(host_clock.translate(0, 100), std::runtime_error);
}

TEST(FixedClockMapping, AcceptsToleranceBoundaryAndRejectsBeyondIt)
{
    FixedClockMapping clock;
    clock.update(sample());
    // limit 20 ms + half RTT 0.5 ms，同 Python 的严格大于判断。
    clock.update(sample(-925000000000LL + 20500000, 1000000000));
    EXPECT_TRUE(clock.fault().empty());
    clock.update(sample(-925000000000LL + 20500001, 2000000000));
    EXPECT_FALSE(clock.fault().empty());
}

TEST(FixedClockMapping, RejectsInvalidInputsWithoutAdvancingStream)
{
    EXPECT_THROW(FixedClockMapping(0.0), std::invalid_argument);
    EXPECT_THROW(FixedClockMapping(std::numeric_limits<double>::infinity()), std::invalid_argument);
    FixedClockMapping clock;
    clock.update(sample());
    EXPECT_THROW(clock.translate(0, 0), std::invalid_argument);
    EXPECT_THROW(clock.translate(2, 10), std::invalid_argument);
    EXPECT_EQ(clock.translate(0, 1), 925000000001LL);
    EXPECT_THROW(clock.translate(1, std::numeric_limits<int64_t>::max()), std::invalid_argument);
    EXPECT_EQ(clock.translate(1, 2), 925000000002LL);
}

TEST(FixedClockMapping, QueryHostStepImmediatelyInvalidatesAnActiveSession)
{
    FixedClockMapping clock;
    clock.update(sample());
    clock.translate(0, 100);
    clock.translate(1, 100);
    ReplyFixture fixture;
    fixture.m4 -= 5000001;
    try
    {
        fixture.decode();
        FAIL() << "Host clock step must be detected by the NTP decoder";
    }
    catch (const point_lio_enhance::HostClockStep &)
    {
        clock.reportHostClockStep();
    }
    EXPECT_NE(clock.fault().find("Host clock step"), std::string::npos);
    // 没有成功的新NTP样本时仍须拒绝双流，后续合法查询也不能恢复已失效的会话。
    EXPECT_THROW(clock.translate(0, 101), std::runtime_error);
    EXPECT_THROW(clock.translate(1, 101), std::runtime_error);
    clock.update(sample(-925000000000LL, 5000000000LL));
    EXPECT_THROW(clock.translate(0, 102), std::runtime_error);
    EXPECT_THROW(clock.translate(1, 102), std::runtime_error);
}

TEST(FixedClockMapping, QueryHostStepBeforeInitializationStaysLatched)
{
    FixedClockMapping clock;
    clock.reportHostClockStep();
    EXPECT_FALSE(clock.ready());
    clock.update(sample());
    EXPECT_TRUE(clock.ready());
    EXPECT_THROW(clock.translate(0, 100), std::runtime_error);
    EXPECT_THROW(clock.translate(1, 100), std::runtime_error);
}

TEST(FixedClockMapping, DetectsHostStepsWithoutFurtherNtpReplies)
{
    for (const int64_t step : {-100000000LL, 100000000LL})
    {
        FixedClockMapping clock;
        const auto initial = sample();
        clock.update(initial);
        clock.observeHostTime(initial.host_ns + 1000000, initial.monotonic_ns + 1000000);
        EXPECT_EQ(clock.translate(0, 100), 925000000100LL);
        // 模拟查询之间发生跳变，之后没有任何 NTP update。
        clock.observeHostTime(initial.host_ns + 2000000 + step, initial.monotonic_ns + 2000000);
        EXPECT_NE(clock.fault().find("Host clock step"), std::string::npos);
        EXPECT_THROW(clock.translate(0, 101), std::runtime_error);
        EXPECT_THROW(clock.translate(1, 101), std::runtime_error);
        clock.observeHostTime(initial.host_ns + 3000000 + step, initial.monotonic_ns + 3000000);
        EXPECT_THROW(clock.translate(0, 102), std::runtime_error);
    }
}

TEST(FixedClockMapping, HostObservationUsesConfiguredStrictTolerance)
{
    FixedClockMapping clock;
    const auto initial = sample();
    clock.update(initial);
    clock.observeHostTime(initial.host_ns + 1000000000 + 20000000,
                          initial.monotonic_ns + 1000000000);
    EXPECT_TRUE(clock.fault().empty());
    clock.observeHostTime(initial.host_ns + 2000000000 + 40000001,
                          initial.monotonic_ns + 2000000000);
    EXPECT_FALSE(clock.fault().empty());
}

TEST(NtpWire, EncodesKnownEpochAndFractionInNetworkByteOrder)
{
    const auto packet = point_lio_enhance::detail::makeNtpRequest(500000000);
    EXPECT_EQ(packet[0], 0x23);
    // Unix epoch is NTP 0x83aa7e80，半秒为32位小数0x80000000。
    const std::array<uint8_t, 8> expected{{0x83, 0xaa, 0x7e, 0x80, 0x80, 0, 0, 0}};
    EXPECT_TRUE(std::equal(expected.begin(), expected.end(), packet.begin() + 40));
    EXPECT_THROW(point_lio_enhance::detail::makeNtpRequest(3000000000000000000LL),
                 std::invalid_argument);
}

TEST(NtpWire, DecodesFourStampOffsetAndRootDispersion)
{
    ReplyFixture fixture;
    fixture.reply[8] = 0;
    fixture.reply[9] = 1;
    fixture.reply[10] = 0x80;
    fixture.reply[11] = 0;
    const auto measured = fixture.decode();
    EXPECT_EQ(measured.offset_ns, -925010000000LL);
    EXPECT_EQ(measured.rtt_ns, 20000000);
    EXPECT_EQ(measured.monotonic_ns, fixture.m1 + 10000000);
    EXPECT_EQ(measured.host_ns, fixture.t1 + 10000000);
    EXPECT_EQ(measured.root_dispersion_ns, 1500000000);
}

TEST(NtpWire, UsesPythonFloorForNegativeOddNanosecondOffset)
{
    ReplyFixture fixture;
    fixture.t1 += 1;
    fixture.t4 = fixture.t1 + 999999;
    fixture.m4 = fixture.m1 + 999999;
    // 回包 server stamps 为原来的整秒，偏移和为负奇数纳秒。
    EXPECT_EQ(fixture.decode().offset_ns, -925000500001LL);
}

TEST(NtpWire, RejectsShortOrUnrelatedResponse)
{
    ReplyFixture fixture;
    EXPECT_THROW(fixture.decode(47), std::runtime_error);
    fixture.reply[24] ^= 1;
    EXPECT_THROW(fixture.decode(), std::runtime_error);
}

TEST(NtpWire, RejectsUnsynchronizedServerAndWrongModeOrStratum)
{
    ReplyFixture fixture;
    fixture.reply[0] = 0xe4;
    EXPECT_THROW(fixture.decode(), std::runtime_error);
    fixture.reply[0] = 0x23;
    EXPECT_THROW(fixture.decode(), std::runtime_error);
    fixture.reply[0] = 0x24;
    fixture.reply[1] = 0;
    EXPECT_THROW(fixture.decode(), std::runtime_error);
    fixture.reply[1] = 16;
    EXPECT_THROW(fixture.decode(), std::runtime_error);
}

TEST(NtpWire, RejectsHostStepAndExcessRoundTrip)
{
    ReplyFixture fixture;
    fixture.m4 -= 5000001;
    EXPECT_THROW(fixture.decode(), point_lio_enhance::HostClockStep);
    fixture.m4 = fixture.m1 + 100000001;
    fixture.t4 = fixture.t1 + 100000001;
    EXPECT_THROW(fixture.decode(), std::runtime_error);
}

TEST(NtpWire, ClampsAcceptedSmallNegativeRoundTripAndRejectsLargerOne)
{
    ReplyFixture fixture;
    // 服务器处理时长250ms，主机时长略短。0.25s可由NTP定点格式精确表示。
    fixture.setServerStamps(fixture.t1 - 925000000000LL,
                           fixture.t1 - 925000000000LL + 250000000);
    fixture.t4 = fixture.t1 + 249000000;
    fixture.m4 = fixture.m1 + 249000000;
    EXPECT_EQ(fixture.decode().rtt_ns, 0);
    fixture.t4 -= 1;
    fixture.m4 -= 1;
    EXPECT_THROW(fixture.decode(), std::runtime_error);
}
