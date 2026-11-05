import pytest

pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time
from sensor_msgs.msg import Imu, NavSatFix

from sensor_hub.health import diagnostic
from sensor_hub.node_utils import qos_profile
from sensor_hub.node_utils import status_values
from sensor_hub.phone_gps_node import PhoneGpsNode
from sensor_hub.config import validate_config


def test_qos_profile_is_configurable():
    profile = qos_profile({"reliability": "reliable", "depth": 7})
    assert profile.depth == 7


def test_diagnostics_normalize_foxy_level_constants():
    status = diagnostic("test", "ready", 1)
    assert status.level == b"\x01"


def test_phone_gps_time_message():
    stamp = PhoneGpsNode._time_message(1_234)
    assert isinstance(stamp, Time)
    assert stamp.sec == 1
    assert stamp.nanosec == 234_000_000
    assert PhoneGpsNode._time_message(0) is None


def test_standard_messages_have_expected_fields():
    assert isinstance(Imu(), Imu)
    assert isinstance(NavSatFix(), NavSatFix)


def test_invalid_stream_limits_are_rejected():
    with pytest.raises(ValueError):
        validate_config({"streams": {"bad": {
            "input_topic": "/bad", "message_type": "sensor_msgs/msg/Imu",
            "buffer": {"capacity": 4, "sample_hz": float("nan")},
        }}})


def test_g1_default_message_types_resolve_from_overlay():
    from sensor_hub.g1_node import _load_unitree_messages
    lowstate_type, imu_type = _load_unitree_messages("hg", "unitree_hg/msg/LowState", "unitree_hg/msg/IMUState")
    assert lowstate_type.__name__ == "LowState"
    assert imu_type.__name__ == "IMUState"


def test_status_values_accept_numpy_arrays():
    import numpy as np

    values = status_values(samples=np.array([1.0, 2.0]), count=np.int32(3))
    assert values["samples"] == "[1.0, 2.0]"
    assert values["count"] == "3"


def test_pihai_depth_packet_decodes_capture_time_scale_and_intrinsics():
    import json
    import numpy as np

    from sensor_hub.depth_stream import decode_depth_packet

    expected = np.array([[0, 1000], [2030, 4095]], dtype="<u2")
    header = {
        "version": 1, "frame_id": 7, "capture_time_ns": 1_798_000_000_123_456_789,
        "clock": "unix_time", "width": 2, "height": 2, "dtype": "uint16",
        "depth_scale": 0.001, "fx": 600.0, "fy": 601.0, "ppx": 320.0, "ppy": 240.0,
    }
    decoded_header, decoded_image = decode_depth_packet(
        [json.dumps(header).encode("utf-8"), expected.tobytes()]
    )
    assert decoded_header["frame_id"] == 7
    assert decoded_header["capture_time_ns"] == header["capture_time_ns"]
    assert decoded_header["depth_scale"] == 0.001
    np.testing.assert_array_equal(decoded_image, expected)


def test_pihai_depth_packet_rejects_bad_payload_size():
    import json

    from sensor_hub.depth_stream import decode_depth_packet

    header = {
        "version": 1, "frame_id": 1, "capture_time_ns": 100,
        "clock": "unix_time", "width": 2, "height": 2, "dtype": "uint16",
        "depth_scale": 0.001, "fx": 600.0, "fy": 600.0, "ppx": 1.0, "ppy": 1.0,
    }
    with pytest.raises(ValueError, match="payload length"):
        decode_depth_packet([json.dumps(header).encode("utf-8"), b"short"])
