"""Check typed image payloads against real ROS serialization without opening devices."""
import json
import threading
import time
from array import array
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("rclpy")
from builtin_interfaces.msg import Time
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Image

import sensor_hub.realsense_node as module


def memory_node():
    images = []
    publisher = SimpleNamespace(publish=images.append)
    node = SimpleNamespace(
        _stop=threading.Event(), _shared_lock=threading.Lock(), _auxiliary_state={},
        shared_max_capture_age=2.0, shared_future_tolerance=0.25, shared_rcv_hwm=2,
        depth_frame_id="depth", color_frame_id="color", depth_pub=publisher, color_pub=publisher,
        depth_info_pub=SimpleNamespace(publish=lambda _: None),
        color_info_pub=SimpleNamespace(publish=lambda _: None),
        _shared_state={"last_capture_time_ns": None, "last_frame_id": None,
                       "last_receive_monotonic": None, "last_receive_hz": 0.0, "received_count": 0},
        _stamp_from_ms=lambda _: Time(sec=123, nanosec=456),
        get_logger=lambda: SimpleNamespace(warning=lambda message: pytest.fail(message)),
    )
    return node, images


def assert_payload(image, expected, encoding, frame_id, stamp):
    assert isinstance(image.data, array) and image.data.typecode == "B"
    wire = serialize_message(image)
    restored = deserialize_message(wire, Image)
    assert (restored.height, restored.width) == expected.shape[:2]
    assert restored.step == expected.shape[1] * (3 if encoding == "rgb8" else 2)
    assert restored.encoding == encoding and restored.is_bigendian == 0
    assert restored.header.frame_id == frame_id and restored.header.stamp == stamp
    assert bytes(restored.data) == expected.tobytes(order="C")


@pytest.mark.parametrize("kind", ["depth", "color"])
def test_local_images_keep_pixels_layout_encoding_and_stamp(kind):
    node, images = memory_node()
    if kind == "depth":
        data = np.arange(48, dtype=np.uint16).reshape(6, 8)[::2, ::2]
        module.RealSenseNode._publish_depth(node, data, 0.001, 123000.0, None)
    else:
        data = np.arange(144, dtype=np.uint8).reshape(6, 8, 3)[::2, ::2]
        module.RealSenseNode._publish_color(node, data, 123000.0, None)
    expected = data.copy()
    data.fill(0)
    assert_payload(images[0], expected, "16UC1" if kind == "depth" else "rgb8",
                   kind, Time(sec=123, nanosec=456))


def test_shared_depth_preserves_original_capture_and_pixels():
    node, images = memory_node()
    now = time.time_ns()
    data = np.arange(48, dtype=np.uint16).reshape(6, 8)[::2, ::2]
    expected = data.copy()
    header = dict(version=1, clock="unix_time", frame_id=17, capture_time_ns=now,
                  width=data.shape[1], height=data.shape[0], dtype="uint16", depth_scale=0.001,
                  fx=600.0, fy=601.0, ppx=1.0, ppy=1.0)
    module.RealSenseNode._publish_shared_depth(node, header, data)
    data.fill(0)
    assert_payload(images[0], expected, "16UC1", "depth",
                   Time(sec=now // 1_000_000_000, nanosec=now % 1_000_000_000))
    assert node._shared_state["last_frame_id"] == 17
    assert node._shared_state["last_capture_time_ns"] == now


def test_shared_color_keeps_pixels_encoding_and_capture_time(monkeypatch):
    node, images = memory_node()
    now = time.time_ns()
    data = np.arange(144, dtype=np.uint8).reshape(6, 8, 3)
    header = dict(version=1, clock="unix_time", frame_id=18, capture_time_ns=now,
                  width=8, height=6, dtype="uint8", encoding="rgb8", channels=3)
    packets = [[json.dumps(header).encode(), data.tobytes()]]

    class Socket:
        def setsockopt(self, *_):
            pass

        def connect(self, _):
            pass

        def poll(self, timeout, _):
            if timeout and not packets:
                node._stop.set()
            return bool(packets)

        def recv_multipart(self):
            return packets.pop(0)

        def close(self, _):
            pass

    context = SimpleNamespace(socket=lambda _: Socket(), term=lambda: None)
    zmq = SimpleNamespace(Context=lambda: context, SUB=1, LINGER=2, RCVHWM=3, SUBSCRIBE=4, POLLIN=5)
    monkeypatch.setattr(module, "_import_zmq", lambda: zmq)
    module.RealSenseNode._shared_auxiliary_loop(node, "color", "mock-only")
    assert len(images) == 1
    assert_payload(images[0], data, "rgb8", "color",
                   Time(sec=now // 1_000_000_000, nanosec=now % 1_000_000_000))
    assert node._auxiliary_state["color"]["capture_time_ns"] == now
