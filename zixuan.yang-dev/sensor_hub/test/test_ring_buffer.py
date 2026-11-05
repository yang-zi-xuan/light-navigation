import threading

from sensor_hub.messages import SampleMeta
from sensor_hub.ring_buffer import RingBuffer


def meta(stamp, sequence=0):
    return SampleMeta("/test", "test/Message", stamp, stamp, sequence)


def test_drop_oldest_and_snapshot_isolation():
    buffer = RingBuffer("test", capacity=2)
    value = {"values": [1]}
    buffer.append(value, meta(1))
    value["values"].append(99)
    buffer.append({"values": [2]}, meta(2))
    buffer.append({"values": [3]}, meta(3))

    snapshot = buffer.latest()
    assert snapshot.data == {"values": [3]}
    snapshot.data["values"].append(100)
    assert buffer.latest().data == {"values": [3]}
    assert [item.data["values"][0] for item in buffer.last_n(10)] == [2, 3]
    assert buffer.stats().dropped_count == 1


def test_range_and_nearest_use_sensor_time():
    buffer = RingBuffer("test", capacity=10)
    for stamp in (100, 200, 300):
        buffer.append(stamp, meta(stamp))
    assert [item.data for item in buffer.range(150, 250)] == [200]
    assert buffer.nearest(260).data == 300
    assert buffer.nearest(260, max_delta_ns=10) is None


def test_concurrent_read_and_write():
    buffer = RingBuffer("test", capacity=32)
    errors = []

    def writer():
        try:
            for stamp in range(1, 1000):
                buffer.append(stamp, meta(stamp))
        except Exception as error:  # pragma: no cover - assertion reports thread failures
            errors.append(error)

    thread = threading.Thread(target=writer)
    thread.start()
    while thread.is_alive():
        buffer.latest()
        buffer.last_n(4)
        buffer.range()
    thread.join()
    assert not errors
    assert buffer.stats().size <= 32
