from sensor_hub.messages import SampleMeta
from sensor_hub.ring_buffer import RingBuffer


def test_sample_hz_limits_writes():
    buffer = RingBuffer("test", capacity=10, sample_hz=10.0)
    for stamp in (0, 20_000_000, 50_000_000, 100_000_000, 150_000_000, 200_000_000):
        buffer.append(stamp, SampleMeta("/test", "test/Message", stamp, stamp, 0))
    stats = buffer.stats()
    assert stats.received_count == 6
    assert stats.buffered_count == 3
    assert stats.sampled_out_count == 3
    assert [item.data for item in buffer.last_n(10)] == [0, 100_000_000, 200_000_000]


def test_retention_and_byte_limits():
    buffer = RingBuffer("test", capacity=10, retention_seconds=1.0, max_bytes=3)
    for stamp in (0, 500_000_000, 1_000_000_000, 1_500_000_000):
        buffer.append("x", SampleMeta("/test", "test/Message", stamp, stamp, 0), size_bytes=2)
    assert len(buffer.last_n(10)) == 1
    assert buffer.stats().dropped_count == 3
