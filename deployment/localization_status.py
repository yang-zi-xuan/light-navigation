"""Read-only snapshot for the operator's ./astra status command."""
import json
import os
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node("astra_status_reader")
    observed = {}
    source = os.environ.get("ASTRA_ODOMETRY_SOURCE", "lidar")

    def record(name, message):
        try:
            fields = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if isinstance(fields, dict):
            observed[name] = dict(fields, available=True)

    try:
        node.create_subscription(String, "/sensors/phone/frame_timing",
                                 lambda msg: record("phone_timing", msg), qos_profile_sensor_data)
        if source == "lidar":
            node.create_subscription(String, "/g1/localization/status",
                                     lambda msg: record("localization", msg), qos_profile_sensor_data)
        else:
            def body_status(message):
                for diagnostic in message.status:
                    if diagnostic.name == "g1/body_odom":
                        fields = {item.key: item.value for item in diagnostic.values}
                        stamp = fields.get("mapped_stamp_ns", "")
                        observed["localization"] = dict(available=True, mode=fields.get("mode"),
                            translation_valid=fields.get("translation_valid") == "true", reason=diagnostic.message,
                            mapped_stamp_ns=int(stamp) if stamp.isdecimal() else None)
                        break
            node.create_subscription(DiagnosticArray, "/g1/body_odom/status", body_status, qos_profile_sensor_data)
        deadline = time.monotonic() + 2
        while len(observed) < 2 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        now = time.time_ns()
        for key in ("localization", "phone_timing"):
            fields = observed.setdefault(key, {"available": False})
            stamp = fields.get("capture_unix_ns") if key == "phone_timing" else fields.get("mapped_stamp_ns")
            if key == "localization" and isinstance(fields.get("stamp_s"), (int, float)):
                stamp = int(fields["stamp_s"] * 1e9)
            if type(stamp) is int and stamp > 0:
                fields["age_ms"] = round((now - stamp) / 1e6, 1)
        observed["odometry_source"] = source
        print(json.dumps(observed, ensure_ascii=False))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
