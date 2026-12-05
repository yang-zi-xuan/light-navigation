import json
from types import SimpleNamespace
import unittest

from agent_harness.phone_navigation import navigation_record_from_message, navigation_observation


class TargetMetadataTests(unittest.TestCase):
    def test_idle_target_keeps_uuid_full_ordered_waypoints_and_coordinate_labels(self):
        points = [{"longitude": 116 + index / 100, "latitude": 39 + index / 100,
                   "coordinate_system": "gcj02", "name": "x" * 256 if index == 0 else str(index)} for index in range(8)]
        value = {"schema_version": 1, "source": "amap_web_walking", "state": "idle", "ok": False,
                 "target_request_id": "a" * 32, "target_waypoints": points, "target_update_status": "accepted"}
        result = navigation_observation(navigation_record_from_message(SimpleNamespace(data=json.dumps(value)), "/nav"), "/nav")
        self.assertEqual(result["target_request_id"], "a" * 32)
        self.assertEqual(result["target_waypoints"], points)
        self.assertEqual(result["target_update_status"], "accepted")
        self.assertFalse(result["ok"] or result["navigable"])
        self.assertIsNone(result["navigation"])

    def test_invalid_waypoints_do_not_expose_partial_or_unknown_data(self):
        for points in [[{"longitude": 1, "latitude": 2}], [{"longitude": True, "latitude": 2, "coordinate_system": "gcj02"}], [{}] * 9]:
            value = {"schema_version": 1, "source": "amap_web_walking", "state": "idle", "target_waypoints": points,
                     "target_request_id": "../../unsafe", "api_key": "private-value"}
            result = navigation_observation(navigation_record_from_message(SimpleNamespace(data=json.dumps(value)), "/nav"), "/nav")
            self.assertIsNone(result["target_waypoints"])
            self.assertNotIn("target_request_id", result)
            self.assertNotIn("private-value", json.dumps(result))


if __name__ == "__main__":
    unittest.main()
