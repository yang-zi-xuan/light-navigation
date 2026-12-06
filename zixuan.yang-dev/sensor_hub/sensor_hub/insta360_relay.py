"""Publish the image or video output from the shared Insta360 SDK preview."""

import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


class Insta360Relay(Node):
    def __init__(self, mode):
        super().__init__("insta360_" + mode)
        self.output = self.create_publisher(
            CompressedImage, "/sensors/insta360/" + mode + "/compressed", qos_profile_sensor_data
        )
        self.interval = 1.0 if mode == "image" else 0
        self.next_sample = 0.0
        self.create_subscription(
            CompressedImage, "/sensors/insta360/preview/compressed", self.receive, qos_profile_sensor_data
        )

    def receive(self, msg):
        now = time.monotonic()
        if now >= self.next_sample:
            self.output.publish(msg)
            self.next_sample = now + self.interval


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("image", "video"))
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Insta360Relay(args.mode)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
