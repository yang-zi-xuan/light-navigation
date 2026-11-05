"""客户端抽样保留每个时间片、字段布局与独立反馈状态。"""

import struct
from g1_console.cloud_delivery import CloudDelivery


def frame(index):
    return {
        "revision": index,
        "source_sequence": index,
        "received_at": index / 100,
        "rate_hz": 100,
        "transform": {"x": index},
        "message": {
            "width": 10,
            "height": 2,
            "point_step": 4,
            "row_step": 44,
            "is_bigendian": True,
            "fields": [{"name": "x", "offset": 0}],
            "data": b"".join(struct.pack(">I", i) for i in range(10))
            + b"pad!"
            + b"".join(struct.pack(">I", i) for i in range(10, 20))
            + b"pad!",
        },
    }


def test_sampling_preserves_every_time_slice_layout_values_and_phase_without_mutation():
    delivery = CloudDelivery(800)
    outputs = [delivery.sample(frame(i), 1, 1000) for i in range(1, 101)]
    assert [item["source_sequence"] for item in outputs] == list(range(1, 101))
    values = set()
    for i, item in enumerate(outputs, 1):
        message = item["message"]
        assert item["received_at"] == i / 100 and item["transform"] == {"x": i}
        assert message["width"] == 2 and message["row_step"] == 8 and message["height"] == 1
        assert message["is_bigendian"] and message["fields"] == frame(i)["message"]["fields"]
        assert item["stream_source_points"] == 20 and item["stream_sampled_points"] == 18
        values.update(struct.unpack(">II", message["data"]))
    assert values == set(range(20))
    assert len(frame(1)["message"]["data"]) == 88


def test_feedback_reduces_only_slow_client_and_respects_budget_boundaries():
    slow, fast = CloudDelivery(1024 * 1024), CloudDelivery(1024 * 1024)
    slow.sent(1, 0)
    slow.acknowledge(1, 0.05)
    slow.sent(2, 1)
    slow.acknowledge(2, 1.5)
    assert slow.minimum <= slow.budget < fast.budget
    for i in range(2, 300):
        slow.sent(i + 1, i)
        slow.acknowledge(i + 1, i + 0.01)
    assert slow.budget == slow.maximum
    assert not slow.pending


def test_padded_organized_cloud_respects_wire_budget_even_without_point_sampling():
    delivery = CloudDelivery(1024 * 1024)
    item = frame(1)
    item["message"] = {
        **item["message"],
        "width": 2,
        "height": 1,
        "row_step": 100000,
        "data": struct.pack(">II", 1, 2) + b"0" * 99992,
    }
    result = delivery.sample(item, 1, 64)
    assert result["message"]["data"] == struct.pack(">II", 1, 2)
    assert result["message"]["row_step"] == 8 and result["stream_sampled_points"] == 0


def test_callback_instant_rate_does_not_change_sampling_density():
    delivery = CloudDelivery(800)
    counts = []
    for i in range(1, 101):
        item = {**frame(i), "rate_hz": 100000 if i % 2 else 1}
        counts.append(delivery.sample(item, 1, 1000)["message"]["width"])
    assert set(counts) == {2}


def test_latest_snapshot_uses_packet_budget_without_initial_hundred_hz_sampling():
    delivery = CloudDelivery(800)
    result = delivery.sample(frame(1), 24, 64, rate_limited=False)
    assert result["message"]["width"] == 16
    assert len(result["message"]["data"]) == 64
    assert result["stream_source_points"] == 20 and result["stream_sampled_points"] == 4
    assert "stream_bytes_per_second" not in result and not delivery.rates


def test_cumulative_ack_measures_oldest_unconfirmed_batch_and_resets_health():
    delivery = CloudDelivery(1024 * 1024)
    delivery.sent(1, 0)
    delivery.acknowledge(1, 0.02)
    original = delivery.budget
    delivery.sent(2, 1.0)
    delivery.sent(3, 1.9)
    delivery.acknowledge(3, 2.0)
    assert delivery.budget == original * 0.7
    assert delivery.healthy_since is None and not delivery.pending
    delivery.sent(4, 2.01)
    delivery.acknowledge(4, 2.5)
    assert delivery.budget == original * 0.7  # 持续异常在 1 s 内不重复缩减。


def test_budget_growth_requires_five_continuous_healthy_seconds_and_is_rate_limited():
    import pytest

    delivery = CloudDelivery(1024 * 1024)
    original = delivery.budget
    for index in range(61):
        now = index / 10
        delivery.sent(index + 1, now)
        delivery.acknowledge(index + 1, now + 0.01)
        if index < 50:
            assert delivery.budget == original
    assert delivery.budget == pytest.approx(original * 1.05)
    # 中等等待打断连续健康期，下一次探涨必须再经历完整 5 s。
    delivery.sent(100, 6.0)
    delivery.acknowledge(100, 6.2)
    assert delivery.healthy_since is None
    for index in range(44):
        now = 6.3 + index / 10
        delivery.sent(101 + index, now)
        delivery.acknowledge(101 + index, now + 0.01)
    assert delivery.budget == pytest.approx(original * 1.05)
    delivery.sent(200, 11.4)
    delivery.acknowledge(200, 11.41)
    assert delivery.budget == pytest.approx(original * 1.05 * 1.05)
    # 长时间没有 ACK 不能算作健康样本，恢复后的首条确认不探涨。
    delivery.sent(201, 20.0)
    delivery.acknowledge(201, 20.01)
    assert delivery.budget == pytest.approx(original * 1.05 * 1.05)
