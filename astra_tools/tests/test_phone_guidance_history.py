"""Bridge-level coverage for the read-only historical walking instructions."""

import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from agent_harness.phone_navigation import instruction_with_amap
from agent_harness.ros_subscribers import RosSensorNode
from test_phone_navigation import NavigationBuffer, entry_snapshot, snapshot


class WalkingGuidanceHistoryTests(unittest.TestCase):
    def setUp(self):
        self.now = 100
        clock = patch("time.monotonic_ns", side_effect=lambda: round(self.now * 1e9))
        clock.start()
        self.addCleanup(clock.stop)
        self.node = NavigationBuffer()
        self.node._rgb = None
        self.node.phone_gps_topic = "/gps"
        self.node.phone_gps_freshness_ms = 5000
        self.route = dict(snapshot(), route_id="route", route_version="a" * 64,
                          target_request_id="destination1", target_update_status="accepted", status="ok")
        self.waiting = dict(self.route, state="waiting_location", status="waiting_location",
                            error_code="location_unavailable", ok=False, fresh=False, navigable=False,
                            effective_location_age_seconds=None, location=None, navigation=None)

    def publish(self, payload):
        self.node._phone_navigation_cb(SimpleNamespace(data=json.dumps(payload)))

    def test_route_entry_is_not_remembered_as_a_confirmed_road_step(self):
        self.publish(self.route)
        entry = entry_snapshot()
        self.publish(dict(self.route, navigation=entry["navigation"], compass=entry["compass"]))
        self.assertTrue(self.node.phone_navigation()["navigable"])
        self.publish(self.waiting)
        self.assertNotIn("last_confirmed_guidance", self.node.phone_navigation())

    def test_missing_fix_retains_only_historical_guidance_with_monotonic_age(self):
        self.publish(self.route)
        self.assertNotIn("last_confirmed_guidance", self.node.phone_navigation())
        self.now += 1
        self.publish(self.waiting)
        self.now += 2
        for view in (self.node.phone_navigation(), RosSensorNode.snapshot(self.node)["sensors"]["phone_navigation"]):
            self.assertFalse(view["ok"] or view["navigable"])
            self.assertIsNone(view["navigation"])
            last = view["last_confirmed_guidance"]
            self.assertEqual(last["navigation"]["instruction"], self.route["navigation"]["instruction"])
            self.assertEqual(last["navigation"]["remaining_distance_m"], 125)
            self.assertAlmostEqual(last["age_seconds"], 3.2)
        instruction, status = instruction_with_amap("go", True, self.node.phone_navigation)
        self.assertEqual(instruction, "go")
        self.assertFalse(status["applied"])
        self.now += 1
        newer = dict(self.route, navigation=dict(self.route["navigation"], remaining_distance_m=79))
        self.publish(newer)
        self.publish(self.waiting)
        self.assertEqual(self.node.phone_navigation()["last_confirmed_guidance"]["navigation"]["remaining_distance_m"], 79)

    def test_fix_expires_between_samples_without_expiring_live_transport(self):
        self.publish(dict(self.route, effective_location_age_seconds=4.8))
        self.now += 1
        view = self.node.phone_navigation()
        self.assertIsNone(view["navigation"])
        self.assertAlmostEqual(view["last_confirmed_guidance"]["age_seconds"], 5.8)
        self.now += 6
        self.assertNotIn("last_confirmed_guidance", self.node.phone_navigation())
        self.publish(self.waiting)
        self.assertNotIn("last_confirmed_guidance", self.node.phone_navigation())

    def test_publication_after_disconnect_route_change_or_termination_cannot_revive_history(self):
        cases = [{"state": state, "status": state} for state in
                 ("idle", "stopped", "arrived", "planning", "off_route", "error", "api_key_missing")]
        cases.extend([{"status": "disconnected"}, {"status": "stale"}, {"snapshot_age_seconds": 6},
                      {"session_id": "walk-2"}, {"session_id": ""}, {"seq": 0},
                      {"target_request_id": "destination2"}, {"target_update_status": "cleared"},
                      {"destination": dict(self.route["destination"], latitude=31.9)},
                      {"destination": None}, {"route_id": "new"}, {"route_version": "b" * 64},
                      {"target_waypoints": [self.route["destination"]]}])
        for changed in cases:
            with self.subTest(changed=changed):
                self.publish(self.route)
                self.publish(dict(self.waiting, **changed))
                self.assertNotIn("last_confirmed_guidance", self.node.phone_navigation())
                self.publish(self.waiting)
                self.assertNotIn("last_confirmed_guidance", self.node.phone_navigation())

    def test_malformed_publication_discards_history(self):
        self.publish(self.route)
        self.node._phone_navigation_cb(SimpleNamespace(data="!"))
        self.publish(self.waiting)
        self.assertNotIn("last_confirmed_guidance", self.node.phone_navigation())
