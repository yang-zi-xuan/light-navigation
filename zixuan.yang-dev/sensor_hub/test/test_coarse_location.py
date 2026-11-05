"""Optional coarse context remains independent when the strict ROS cache expires."""
import ast
import importlib.util
import json
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest


ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("coarse_sensor_reader", ROOT / "phone_gps/read_navigation.py")
reader = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reader)


def fixture():
    return {"schema_version": 1, "source": "phone_coarse_location", "enabled": True,
            "provider_id": "system", "state": "ready", "seq": 1, "updated_at_unix_ms": 1,
            "updated_elapsed_realtime_ms": 100000,
            "location": {"longitude": 116.3, "latitude": 39.9, "coordinate_system": "wgs84", "provider": "network",
                         "accuracy_m": 50, "age_ms": 1000, "is_mock": False, "fix_elapsed_realtime_ms": 99000},
            "map_location": None, "target": None,
            "limits": {"max_location_age_ms": 30000, "max_accuracy_m": 200, "bearing_min_distance_accuracy_ratio": 3}}


class CoarseRosTests(unittest.TestCase):
    def test_ros_cached_publish_expires_each_module_using_its_own_policy(self):
        source = ROOT / "sensor_hub/sensor_hub/phone_navigation_node.py"
        tree = ast.parse(source.read_text(encoding="utf-8"))
        cls = next(node for node in tree.body if isinstance(node, ast.ClassDef))
        cls.body = [method for method in cls.body if isinstance(method, ast.FunctionDef) and method.name == "_tick"]
        tree.body = [cls]
        env = {"Node": object, "time": SimpleNamespace(monotonic=lambda: 106), "json": json,
               "String": lambda **kwargs: kwargs, "threading": threading}
        exec(compile(tree, str(source), "exec"), env)
        snapshot = reader.failure_snapshot("missing_state")
        snapshot["coarse_location"] = reader.coarse_module.sanitize_snapshot(fixture(), 101)
        sent = []
        node = SimpleNamespace(_lock=threading.Lock(), _inflight=True, _stopping=threading.Event(),
                               _result=snapshot, _received_monotonic=100, _next_poll=0, reader=reader,
                               max_snapshot_age_seconds=5, max_location_age_seconds=5,
                               publisher=SimpleNamespace(publish=sent.append), status_publisher=SimpleNamespace(publish=sent.append))
        env["PhoneNavigationNode"]._tick(node)
        value, status = [json.loads(message["data"]) for message in sent]
        self.assertFalse(value["ok"] or value["navigable"])
        self.assertIsNone(value["navigation"])
        self.assertTrue(value["coarse_location"]["usable_for_visual_context"])
        self.assertTrue(status["coarse_location"]["usable_for_visual_context"])
        self.assertAlmostEqual(value["coarse_location"]["effective_location_age_seconds"], 8)
        aged = reader.age_snapshot(snapshot, 29)
        self.assertFalse(aged["coarse_location"]["usable_for_visual_context"])


if __name__ == "__main__":
    unittest.main()
