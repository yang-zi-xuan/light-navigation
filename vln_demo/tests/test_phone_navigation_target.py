"""Phone-only target requests must never confuse an acknowledgement with confirmation."""
import copy
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

from agent_harness.phone_navigation_target import (
    PhoneNavigationTargetWriter, TargetFailure, normalize_request, sanitize_result,
)


def arguments():
    return {"coordinate_system": "gcj02", "request_id": "test_target_1",
            "destination": {"longitude": 116.41, "latitude": 39.91, "name": "终点"},
            "waypoints": [{"longitude": 116.40, "latitude": 39.90, "name": "途经点1"},
                          {"longitude": 116.405, "latitude": 39.905, "name": "途经点2"}]}


def response(payload):
    return {"request_id": payload["request_id"], "action": "set", "coordinate_system": "gcj02",
            "destination": payload["destination"], "waypoints": payload["waypoints"],
            "start_requested": payload["start_navigation"], "ok": True, "accepted": True,
            "confirmed": True, "receipt_received": True, "current_target_matches": True,
            "replayed": False, "status": "accepted", "outcome": "accepted", "reason": None,
            "navigation_state": "idle"}


class ValidationTests(unittest.TestCase):
    def test_default_is_idle_phone_target_and_preserves_waypoint_order(self):
        payload = normalize_request(arguments())
        self.assertFalse(payload["start_navigation"])
        self.assertEqual(payload["waypoints"][0]["name"], "途经点1")
        result = sanitize_result(response(payload), payload)
        self.assertTrue(result["confirmed"])
        self.assertFalse(result["navigation_started"])

    def test_invalid_inputs_are_rejected(self):
        for field, value in [("coordinate_system", "wgs84"), ("start_navigation", 1),
                             ("request_id", "a; shell"), ("waypoints", [arguments()["destination"]] * 9),
                             ("extra", "ignored")]:
            item = arguments(); item[field] = value
            with self.subTest(field=field), self.assertRaises(ValueError):
                normalize_request(item)
        for value in [True, float("nan"), 181, "116"]:
            item = arguments(); item["destination"]["longitude"] = value
            with self.subTest(value=value), self.assertRaises(ValueError):
                normalize_request(item)
        for name in ["😀" * 129, "\ud800"]:
            item = arguments(); item["destination"]["name"] = name
            with self.assertRaises(ValueError):
                normalize_request(item)

    def test_same_id_cannot_confirm_another_goal_order_start_or_coordinate_system(self):
        payload = normalize_request(arguments())
        mutations = [lambda r: r["destination"].update(longitude=117),
                     lambda r: r["waypoints"].reverse(),
                     lambda r: r.update(start_requested=True),
                     lambda r: r.update(coordinate_system="wgs84"),
                     lambda r: r.update(action="clear"),
                     lambda r: r.update(outcome="unknown"),
                     lambda r: r.update(status="request_conflict"),
                     lambda r: r.update(receipt_received=False),
                     lambda r: r.update(accepted=False)]
        for mutate in mutations:
            reply = copy.deepcopy(response(payload)); mutate(reply)
            with self.assertRaises(ValueError):
                sanitize_result(reply, payload)

    def test_historical_acceptance_does_not_confirm_current_target(self):
        payload = normalize_request(arguments())
        reply = response(payload)
        reply.update(ok=False, confirmed=False, current_target_matches=False,
                     status="unknown", outcome="unknown", reason="current_target_mismatch")
        result = sanitize_result(reply, payload)
        self.assertTrue(result["accepted"])
        self.assertFalse(result["confirmed"])
        self.assertFalse(result["navigation_started"])

    def test_child_diagnostics_and_unknown_fields_do_not_escape(self):
        payload = normalize_request(arguments()); reply = response(payload)
        reply.update(message="private diagnostic", reason="private_diagnostic", api_key="private",
                     current_target={"debug": "private"}, receipt={"debug": "private"})
        result = sanitize_result(reply, payload)
        self.assertNotIn("private", str(result))


class WriterTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        reader = Path(self.directory.name) / "read_navigation.py"
        reader.write_text("# fixture\n")
        self.settings = SimpleNamespace(phone_navigation_target_enabled=True,
            phone_navigation_target_reader=str(reader), phone_navigation_target_python="python")
        self.writer = PhoneNavigationTargetWriter()

    async def test_invalid_and_disabled_do_not_launch_writer(self):
        with patch.object(self.writer, "_execute", AsyncMock()) as execute:
            item = arguments(); item["destination"]["name"] = "\ud800"
            result = await self.writer.send(item, self.settings)
            self.assertEqual(result["outcome"], "not_sent")
            self.settings.phone_navigation_target_enabled = False
            result = await self.writer.send(arguments(), self.settings)
            self.assertEqual(result["status"], "disabled")
            execute.assert_not_awaited()

    async def test_timeout_is_unknown_without_retry(self):
        with patch.object(self.writer, "_execute", AsyncMock(side_effect=TargetFailure("writer_timeout"))) as execute:
            result = await self.writer.send(arguments(), self.settings)
            self.assertIsNone(result["accepted"])
            self.assertFalse(result["confirmed"])
            self.assertEqual(result["request_id"], "test_target_1")
            execute.assert_awaited_once()

    async def test_confirmed_receipt_and_malformed_response(self):
        reply = response(normalize_request(arguments()))
        with patch.object(self.writer, "_execute", AsyncMock(return_value=reply)):
            self.assertTrue((await self.writer.send(arguments(), self.settings))["confirmed"])
        reply["destination"] = {"longitude": 0, "latitude": 0}
        with patch.object(self.writer, "_execute", AsyncMock(return_value=reply)):
            result = await self.writer.send(arguments(), self.settings)
            self.assertFalse(result["confirmed"])
            self.assertEqual(result["status"], "invalid_writer_response")


if __name__ == "__main__":
    unittest.main()
