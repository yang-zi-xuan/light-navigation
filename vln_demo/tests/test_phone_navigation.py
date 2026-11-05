import copy
import json
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

from agent_harness import mcp_server
from agent_harness.phone_navigation import navigation_observation, navigation_record_from_message
from agent_harness.ros_subscribers import RosSensorNode


TOPIC = "/sensors/phone/navigation"


def snapshot():
    return {
        "schema_version": 1, "source": "amap_web_walking", "state": "navigating",
        "session_id": "walk-1", "seq": 12, "ok": True, "fresh": True, "navigable": True,
        "snapshot_age_seconds": 0.1, "effective_location_age_seconds": 0.2,
        "location": {"latitude": 31.1, "longitude": 117.2, "coordinate_system": "wgs84", "accuracy_m": 4, "is_mock": False},
        "map_location": {"latitude": 31.101, "longitude": 117.201, "coordinate_system": "gcj02", "age_ms": 100},
        "destination": {"latitude": 31.102, "longitude": 117.202, "coordinate_system": "gcj02", "name": "Gate"},
        "navigation": {"instruction": "向前行走后右转", "road": "步行道", "action": "右转",
                       "step_index": 0, "step_count": 3, "remaining_distance_m": 125.0,
                       "remaining_duration_s": 90, "distance_to_next_turn_m": 25,
                       "distance_to_destination_m": 110, "off_route_distance_m": 2,
                       "next_waypoint": {"latitude": 31.1015, "longitude": 117.2015, "coordinate_system": "gcj02"}},
    }


def record(payload=None):
    return navigation_record_from_message(SimpleNamespace(data=json.dumps(snapshot() if payload is None else payload)), TOPIC)


class NavigationBuffer:
    _phone_navigation_cb = RosSensorNode._phone_navigation_cb
    phone_navigation = RosSensorNode.phone_navigation

    def __init__(self):
        self._lock = threading.Lock()
        self._sensors = {"phone_navigation": None}
        self.phone_navigation_topic = TOPIC
        self.phone_navigation_freshness_ms = 5000.0


class PhoneNavigationTests(unittest.TestCase):
    def test_saved_route_identity_survives_without_loading_full_history(self):
        payload = snapshot()
        payload.update(route_id="r_1", route_version="a" * 64, route_saved=True,
                       route_name="Gate", planning_waypoint_count=2, route_history=["private"])
        result = navigation_observation(record(payload), TOPIC)
        self.assertEqual(result["route_id"], "r_1")
        self.assertEqual(result["route_version"], "a" * 64)
        self.assertTrue(result["route_saved"])
        self.assertEqual(result["planning_waypoint_count"], 2)
        self.assertNotIn("route_history", result)

    def test_route_coordinates_and_turns_survive_ros_buffer(self):
        buffer = NavigationBuffer()
        buffer._phone_navigation_cb(SimpleNamespace(data=json.dumps(snapshot())))
        result = buffer.phone_navigation()
        self.assertTrue(result["ok"])
        self.assertEqual(result["navigation"]["instruction"], "向前行走后右转")
        self.assertEqual(result["location"]["coordinate_system"], "wgs84")
        self.assertEqual(result["navigation"]["next_waypoint"]["coordinate_system"], "gcj02")
        self.assertEqual(result["navigation"]["remaining_distance_m"], 125)

    def test_stale_source_and_receive_ages_both_expire_guidance(self):
        for field in ["snapshot_age_seconds", "effective_location_age_seconds", "receive"]:
            payload = snapshot()
            if field != "receive":
                payload[field] = 4.9
            item = record(payload)
            item["receive_time_ns"] -= 300_000_000 if field != "receive" else 6_000_000_000
            result = navigation_observation(item, TOPIC)
            self.assertFalse(result["ok"] or result["fresh"])
            self.assertIsNone(result["navigation"])

    def test_no_key_no_location_errors_and_disconnected_state_have_no_guidance(self):
        for state in ["api_key_missing", "waiting_location", "error", "planning", "off_route", "stopped"]:
            payload = snapshot()
            payload["state"] = state
            result = navigation_observation(record(payload), TOPIC)
            self.assertFalse(result["ok"] or result["navigable"])
            self.assertIsNone(result["navigation"])
        self.assertFalse(navigation_observation(None, TOPIC)["available"])

    def test_arrival_is_valid_information_but_does_not_request_more_movement(self):
        payload = snapshot()
        payload.update(state="arrived", navigable=False)
        result = navigation_observation(record(payload), TOPIC)
        self.assertTrue(result["ok"] and result["fresh"])
        self.assertFalse(result["navigable"])
        self.assertEqual(result["state"], "arrived")

    def test_conversion_age_also_expires_after_ros_receive(self):
        payload = snapshot()
        payload["map_location"]["age_ms"] = 4800
        payload["snapshot_age_seconds"] = 0.0
        item = record(payload)
        item["receive_time_ns"] -= 500_000_000
        result = navigation_observation(item, TOPIC)
        self.assertFalse(result["ok"] or result["fresh"])
        self.assertIsNone(result["navigation"])

    def test_invalid_coordinates_mock_and_nonfinite_distances_are_unusable(self):
        for kind in ["latitude", "coordinate_system", "mock", "distance"]:
            payload = snapshot()
            if kind == "latitude": payload["location"]["latitude"] = 100
            elif kind == "coordinate_system": payload["map_location"]["coordinate_system"] = "wgs84"
            elif kind == "mock": payload["location"]["is_mock"] = True
            else: payload["navigation"]["remaining_distance_m"] = float("nan")
            result = navigation_observation(record(payload), TOPIC)
            self.assertFalse(result["ok"])
            self.assertIsNone(result["navigation"])
            json.dumps(result, allow_nan=False)

    def test_unknown_credentials_and_full_route_are_not_exposed_to_model(self):
        payload = snapshot()
        payload.update(web_service_api_key="hidden-key", route={"private": "hidden-key"})
        payload["navigation"]["key"] = "hidden-key"
        result = navigation_observation(record(payload), TOPIC)
        self.assertNotIn("hidden-key", json.dumps(result))
        self.assertNotIn("route", result)

    def test_bad_json_is_reported_without_echoing_untrusted_data(self):
        item = navigation_record_from_message(SimpleNamespace(data="invalid credential body"), TOPIC)
        result = navigation_observation(item, TOPIC)
        self.assertFalse(result["ok"])
        self.assertNotIn("credential body", json.dumps(result))


class PhoneNavigationMcpTests(unittest.IsolatedAsyncioTestCase):
    async def test_discovery_and_read_only_navigation_tool(self):
        tools = await mcp_server.list_tools(None, None)
        self.assertIn("observe_phone_navigation", {tool.name for tool in tools.tools})
        value = navigation_observation(record(), TOPIC)
        with patch.object(mcp_server, "BRIDGE_ENDPOINT", "tcp://test"), patch.object(mcp_server, "_bridge_request", return_value=value) as request:
            result = await mcp_server.call_tool(None, SimpleNamespace(name="observe_phone_navigation", arguments={}))
        request.assert_called_once_with("phone_navigation")
        self.assertTrue(json.loads(result.content[0].text)["ok"])

    async def test_bridge_failure_and_health(self):
        with patch.object(mcp_server, "_bridge_request", return_value={"ok": False, "error": "bridge unavailable"}):
            result = await mcp_server.call_tool(None, SimpleNamespace(name="observe_phone_navigation", arguments={}))
        self.assertIsNone(json.loads(result.content[0].text)["navigation"])
        with patch.object(mcp_server, "_bridge_snapshot", return_value={"ok": True, "sensors": {"phone_navigation": navigation_observation(record(), TOPIC)}}), \
             patch.object(mcp_server, "_phone_context", AsyncMock(return_value=navigation_observation(record(), TOPIC))):
            result = await mcp_server.call_tool(None, SimpleNamespace(name="sensor_health", arguments={}))
        self.assertTrue(json.loads(result.content[0].text)["phone_navigation"]["ok"])


if __name__ == "__main__":
    unittest.main()
