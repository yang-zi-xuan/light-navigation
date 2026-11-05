"""二进制点云封装保持原始布局和坐标字节，状态继续使用文本 JSON。"""

import base64
import json
import struct

from sensor_msgs.msg import PointCloud2, PointField
from g1_console.configuration import BUDGET_DEFAULTS
from g1_console.display import display_json
from g1_console.stream_packet import DisplayBatch, encode_display, encode_displays


def test_binary_cloud_is_identical_to_ros_bytes_and_json_conversion():
    message = PointCloud2(width=2, height=1, point_step=12, row_step=24)
    message.header.frame_id = "map"
    message.fields = [
        PointField(name=name, offset=i * 4, datatype=7, count=1)
        for i, name in enumerate(("x", "y", "z"))
    ]
    message.data = struct.pack("<ffffff", 1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
    old, _ = display_json(message, "sensor_msgs/msg/PointCloud2", BUDGET_DEFAULTS)
    binary, _ = display_json(message, "sensor_msgs/msg/PointCloud2", BUDGET_DEFAULTS, binary=True)
    assert binary["data"] == base64.b64decode(old["data"]) == bytes(message.data)
    envelope = {
        "kind": "display",
        "type": "sensor_msgs/msg/PointCloud2",
        "message": binary,
        "revision": 7,
    }
    packet = encode_display(envelope)
    assert packet[:4] == b"BPXC"
    length = struct.unpack_from("<I", packet, 4)[0]
    metadata = json.loads(packet[8 : 8 + length])
    assert metadata["revision"] == 7 and "data" not in metadata["message"]
    assert packet[8 + length :] == bytes(message.data)
    assert binary["data"] == bytes(message.data)
    assert json.loads(encode_display({"kind": "state", "state": None}))["kind"] == "state"


def test_empty_binary_cloud_still_has_valid_json_metadata():
    message = PointCloud2(width=0, height=1, point_step=12, row_step=0)
    result, _ = display_json(message, "sensor_msgs/msg/PointCloud2", BUDGET_DEFAULTS, binary=True)
    assert result["data"] == b""


def test_batch_keeps_each_original_time_transform_and_byte_range():
    frames = [
        {
            "kind": "display",
            "type": "sensor_msgs/msg/PointCloud2",
            "revision": i,
            "received_at": i / 100,
            "transform": {"x": i},
            "message": {"data": bytes([i]) * 12},
        }
        for i in range(3)
    ]
    packet = encode_displays(frames, 7)
    assert packet[:4] == b"BPXB"
    size = struct.unpack_from("<I", packet, 4)[0]
    batch = json.loads(packet[8 : 8 + size])
    for i, frame in enumerate(batch["displays"]):
        assert frame["received_at"] == i / 100 and frame["transform"] == {"x": i}
        assert frame["stream_sequence"] == 7
        offset = 8 + size + frame["data_offset"]
        assert packet[offset : offset + frame["data_length"]] == bytes([i]) * 12
    assert all(isinstance(frame["message"]["data"], bytes) for frame in frames)


def test_batch_budget_counts_metadata_wrapper_utf8_and_payload_before_admission():
    import pytest

    frames = [
        {
            "kind": "display",
            "type": "sensor_msgs/msg/PointCloud2",
            "label": "点云" * 30,
            "revision": index,
            "message": {"data": bytes([index]) * 12},
        }
        for index in (1, 2)
    ]
    combined = encode_displays(frames, 9)
    exact = DisplayBatch(9, len(combined))
    assert all(exact.append(frame) for frame in frames)
    assert exact.encode() == combined and exact.point_bytes == 24
    limited = DisplayBatch(9, len(combined) - 1)
    assert limited.append(frames[0])
    previous = limited.encode()
    assert not limited.append(frames[1])
    assert limited.encode() == previous and limited.point_bytes == 12 and len(limited) == 1
    assert not DisplayBatch(9, len(previous) - 1).append(frames[0])
    with pytest.raises(ValueError, match="byte budget"):
        encode_displays(frames, 9, max_bytes=len(combined) - 1)
    text = {"kind": "display", "message": {"label": "中文"}}
    packet = encode_displays([text], 2)
    assert DisplayBatch(2, len(packet.encode("utf-8"))).append(text)
    assert not DisplayBatch(2, len(packet.encode("utf-8")) - 1).append(text)
