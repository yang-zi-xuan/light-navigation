# 缓存重发和页面重连都保留原样本接收年龄。
from types import SimpleNamespace
import threading
from g1_console import ros_gateway


# 固定两次单调时刻读取同一缓存，检查年龄递增、revision 不变且缓存不被读取操作修改。
def test_reconnect_age_uses_original_receipt_without_mutating_cached_envelope(monkeypatch):
    cached = {"layer_id": "cloud", "received_at": 12.0, "revision": 1}
    stats = {"cloud": {"count": 3, "last": 12.0, "hz": 10.0}}
    gateway = SimpleNamespace(
        lock=threading.Lock(),
        latest={"cloud": cached},
        stats=stats,
        conversion_stats={"cloud": {"count": 2, "last": 12.0, "hz": 5.0}},
    )
    monkeypatch.setattr(ros_gateway.time, "monotonic", lambda: 17.5)
    first = ros_gateway.DisplayGateway.displays(gateway)[0]
    assert first["age_seconds"] == 5.5
    # 超过 max(2 s, 三个周期) 没有新消息，频率按 0 报告，累计条数保持。
    assert first["rate_hz"] == 0.0 and first["count"] == 3
    assert first["conversion_rate_hz"] == 0.0 and first["converted_count"] == 2
    assert first["received_at"] == 12.0
    assert "age_seconds" not in cached

    monkeypatch.setattr(ros_gateway.time, "monotonic", lambda: 20.0)
    second = ros_gateway.DisplayGateway.displays(gateway)[0]
    assert second["age_seconds"] == 8.0
    assert second["revision"] == 1
    assert first["age_seconds"] == 5.5
