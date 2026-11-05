"""Print buffer status diagnostics once and exit."""
import argparse
import json
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node


class StatusReader(Node):
    def __init__(self, timeout: float):
        super().__init__("sensor_hub_buffer_status_reader")
        self.done = False
        self.subscription = self.create_subscription(DiagnosticArray, "/sensors/buffer/status", self._callback, 10)
        self.timer = self.create_timer(timeout, self._timeout)

    def _callback(self, message):
        result = []
        for status in message.status:
            values = {item.key: item.value for item in status.values}
            level = status.level
            if isinstance(level, bytes):
                level = level[0] if level else 0
            result.append({"name": status.name, "level": int(level), "message": status.message, "values": values})
        print(json.dumps(result, ensure_ascii=False, indent=2))
        self.done = True

    def _timeout(self):
        if not self.done:
            print("[]")
        self.done = True


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=3.0)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = StatusReader(parsed.timeout)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
