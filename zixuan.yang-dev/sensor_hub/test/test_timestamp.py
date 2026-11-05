from types import SimpleNamespace

from sensor_hub.timestamp import message_sensor_timestamp, message_type_name, ros_time_to_ns


def test_ros_time_and_header_timestamp():
    stamp = SimpleNamespace(sec=12, nanosec=34)
    assert ros_time_to_ns(stamp) == 12_000_000_034
    message = SimpleNamespace(header=SimpleNamespace(stamp=stamp))
    assert message_sensor_timestamp(message) == (12_000_000_034, "header")


def test_zero_or_missing_stamp_uses_receive_time():
    zero = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0)))
    assert message_sensor_timestamp(zero) == (None, "receive")
    assert message_sensor_timestamp(SimpleNamespace()) == (None, "receive")


def test_generated_message_type_name():
    class Imu:  # module is intentionally adjusted like a ROS generated class
        pass

    Imu.__module__ = "sensor_msgs.msg._imu"
    assert message_type_name(Imu()) == "sensor_msgs/msg/Imu"
