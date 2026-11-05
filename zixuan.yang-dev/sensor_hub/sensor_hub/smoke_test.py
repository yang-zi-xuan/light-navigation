"""Run a no-hardware buffer and ROS message smoke test."""
import json
import time

from sensor_msgs.msg import Imu

from .messages import SampleMeta
from .ring_buffer import RingBuffer


def run_smoke_test():
    buffer = RingBuffer("imu", capacity=4, sample_hz=0)
    for index in range(6):
        message = Imu()
        message.angular_velocity.x = float(index)
        stamp = time.time_ns()
        buffer.append(message, SampleMeta("/test/imu", "sensor_msgs/msg/Imu", stamp, stamp, 0))
    assert len(buffer.last_n(10)) == 4
    assert buffer.latest().data.angular_velocity.x == 5.0
    stats = buffer.stats().as_dict()
    assert stats["dropped_count"] == 2
    return {"ok": True, "status": stats}


def main():
    print(json.dumps(run_smoke_test(), indent=2))


if __name__ == "__main__":
    main()
