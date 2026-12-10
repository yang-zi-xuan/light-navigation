"""The live monitor must never label a saved route step as a current maneuver."""
import unittest
from unittest.mock import Mock, patch

from agent_harness import amap_monitor


class MonitorTest(unittest.TestCase):
    def test_late_plan_is_not_used_after_route_change(self):
        reader = Mock()
        raw = {"schema_version": 1, "source": "amap_web_walking", "state": "waiting_location",
               "status": "waiting_location", "snapshot_age_seconds": 0,
               "route_id": "current", "route_version": "a" * 64}
        reader.read_navigation.return_value = raw
        saved = {"step_count": 1, "steps": [{"instruction": "沿新路线走"}]}
        with patch.object(amap_monitor, "_phone_reader", return_value=reader), \
                patch.object(amap_monitor, "read_walking_plan", return_value=saved):
            monitor = amap_monitor.Monitor()
            monitor.completed.put((("previous", "b" * 64), {"steps": [{"instruction": "旧路线"}]}))
            sample = monitor.sample(wait_plan=True)
        self.assertEqual(sample["planned_first_instruction"], "沿新路线走")
        self.assertIsNone(sample["instruction"])
        self.assertIsNone(sample["next_instruction"])
        self.assertIn("供参考", amap_monitor.format_line(sample))

    def test_candidate_route_has_no_turn_until_phone_adopts_it(self):
        reader = Mock()
        reader.read_navigation.return_value = {
            "schema_version": 1, "source": "amap_web_walking", "state": "planning",
            "status": "planning", "error_code": "confirming_reroute", "snapshot_age_seconds": 0,
            "route_id": "old", "route_version": "a" * 64,
        }
        old = {"step_count": 1, "steps": [{"instruction": "沿旧路线走"}]}
        with patch.object(amap_monitor, "_phone_reader", return_value=reader), \
                patch.object(amap_monitor, "read_walking_plan", return_value=old):
            sample = amap_monitor.Monitor().sample(wait_plan=True)
        self.assertEqual(sample["status_label"], "候选路线待确认")
        self.assertIsNone(sample["instruction"])
        self.assertIsNone(sample["planned_first_instruction"])

    def test_map_pin_reports_paired_provider_even_if_newer_gps_is_available(self):
        raw = {"schema_version": 1, "source": "amap_web_walking", "state": "off_route",
               "status": "off_route", "snapshot_age_seconds": 0.3,
               "map_location": {"coordinate_system": "gcj02", "longitude": 2, "latitude": 1,
                                "accuracy_m": 37, "provider": "network", "age_ms": 2000},
               "location": {"coordinate_system": "wgs84", "longitude": 2.01, "latitude": 1,
                            "accuracy_m": 8, "provider": "gps", "age_ms": 200}}
        reader = Mock()
        reader.read_navigation.return_value = raw
        with patch.object(amap_monitor, "_phone_reader", return_value=reader):
            sample = amap_monitor.Monitor().sample()
        self.assertEqual(sample["accuracy_m"], 37)
        self.assertEqual(sample["map_fix"]["provider"], "network")
        self.assertAlmostEqual(sample["fix_age_s"], 2.3, places=1)


    def test_usb_disconnection_is_reported_without_cached_directions(self):
        reader = Mock()
        reader.read_navigation.return_value = {"schema_version": 1, "source": "amap_web_walking",
                                               "state": "error", "status": "disconnected"}
        with patch.object(amap_monitor, "_phone_reader", return_value=reader):
            sample = amap_monitor.Monitor().sample()
        self.assertEqual(sample["status"], "disconnected")
        self.assertIn("USB", sample["status_label"])
        self.assertIsNone(sample["instruction"])
        self.assertIsNone(sample["planned_first_instruction"])
