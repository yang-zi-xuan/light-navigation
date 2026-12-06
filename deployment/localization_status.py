"""Read-only snapshot for the operator's ./astra status command."""
import json
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node("astra_status_reader")
    observed = {}
    topics = {"localization": "/g1/localization/status", "phone_timing": "/sensors/phone/frame_timing"}

    def record(name, message):
        try:
            fields = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if isinstance(fields, dict):
            observed[name] = dict(fields, available=True)

    try:
        for name, topic in topics.items():
            node.create_subscription(String, topic, lambda msg, key=name: record(key, msg), qos_profile_sensor_data)
        deadline = time.monotonic() + 2
        while len(observed) < len(topics) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        now = time.time_ns()
        for key in topics:
            fields = observed.setdefault(key, {"available": False})
            stamp = fields.get("capture_unix_ns") if key == "phone_timing" else None
            if key == "localization" and isinstance(fields.get("stamp_s"), (int, float)):
                stamp = int(fields["stamp_s"] * 1e9)
            if type(stamp) is int and stamp > 0:
                fields["age_ms"] = round((now - stamp) / 1e6, 1)
        print(json.dumps(observed, ensure_ascii=False))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
