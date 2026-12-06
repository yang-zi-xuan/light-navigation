from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
from sensor_hub import insta360_relay


@pytest.mark.parametrize("interval, indexes", [(0., [0, 1, 2]), (1., [0, 2])])
def test_relay_reuses_ingress_image_and_stamp(monkeypatch, interval, indexes):
    published = []
    relay = SimpleNamespace(output=SimpleNamespace(publish=published.append), interval=interval, next_sample=0.)
    timestamps = iter((10., 10.4, 11.1))
    monkeypatch.setattr(insta360_relay, "time", SimpleNamespace(monotonic=lambda: next(timestamps)))
    messages = [object(), object(), object()]
    for msg in messages:
        insta360_relay.Insta360Relay.receive(relay, msg)
    assert published == [messages[i] for i in indexes]
