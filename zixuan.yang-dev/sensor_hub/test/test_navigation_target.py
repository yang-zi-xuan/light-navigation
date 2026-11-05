"""Target commands are explicit, idempotent and confirmed using fresh readback."""
import copy
import importlib.util
import io
import json
from pathlib import Path
import shlex
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("target_test_reader", ROOT / "phone_gps/read_navigation.py")
reader = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reader)
target = reader.target_module


def request(**updates):
    raw = {"schema_version": 1, "request_id": "target_test_1", "action": "set", "coordinate_system": "gcj02",
           "destination": {"longitude": 116.32, "latitude": 39.91, "name": "Gate"},
           "waypoints": [{"longitude": 116.31, "latitude": 39.90, "name": "First"},
                         {"longitude": 116.315, "latitude": 39.905, "name": "Second"}], "start_navigation": False}
    raw.update(updates)
    return target.normalize_request(raw)


def receipt(req, status="accepted"):
    return {"schema_version": 1, "request_id": req["request_id"], "request_hash": "a" * 64, "action": req["action"],
            "coordinate_system": "gcj02", "destination": req["destination"], "waypoints": req["waypoints"],
            "accepted": status == "accepted", "status": status, "reason": None if status == "accepted" else "pending_application",
            "start_requested": req["start_navigation"], "navigation_state": "waiting_location" if req["start_navigation"] else "idle",
            "session_id": "session_1", "updated_at_unix_ms": 1, "updated_elapsed_realtime_ms": 100000, "replayed": False}


def current(req, **updates):
    raw = {"schema_version": 1, "source": "amap_web_walking", "state": "waiting_location" if req["start_navigation"] else "idle",
           "session_id": "session_1", "seq": 2, "updated_at_unix_ms": 1, "updated_elapsed_realtime_ms": 100000,
           "destination": req["destination"], "target_waypoints": req["waypoints"], "target_request_id": req["request_id"],
           "target_update_status": "cleared" if req["action"] == "clear" else "accepted",
           "location": None, "map_location": None, "navigation": None}
    raw.update(updates)
    return raw


def result(code=0, stdout="", stderr=""):
    return SimpleNamespace(returncode=code, stdout=stdout, stderr=stderr)


class PhoneTargetTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.clock = SimpleNamespace(monotonic=lambda: self.now, sleep=self.sleep)

    def sleep(self, seconds):
        self.now += seconds

    def transport(self, req, *, preexisting=False, ack=None, snapshot=None, never_ack=False):
        calls = []
        response = receipt(req) if ack is None else ack
        snapshot = current(req) if snapshot is None else snapshot
        sent = [False]
        def adb(serial, args, deadline):
            self.assertLessEqual(deadline, 14.5)
            calls.append(args)
            if args[:2] == ["am", "start"]:
                sent[0] = True
                self.assertEqual(args[-3], "--es")
                self.assertEqual(args[-2], "target_command_json")
                self.assertEqual(json.loads(args[-1]), req)
                return result()
            if args[-1].startswith("files/navigation_target_results/"):
                if never_ack or not preexisting and not sent[0]:
                    return result(1, stderr="No such file")
                return result(stdout=json.dumps(response))
            if args[-1] == "files/navigation.json":
                return result(stdout=json.dumps(snapshot))
            if args == ["cat", "/proc/uptime"]:
                return result(stdout="100.1 0.0")
            self.fail("Unexpected target transport operation")
        return adb, calls

    def test_normalization_and_invalid_inputs_never_access_adb(self):
        raw = request()
        self.assertEqual(raw["waypoints"][0]["name"], "First")
        self.assertEqual(raw["destination"]["coordinate_system"], "gcj02")
        bad = [("coordinate_system", "wgs84"), ("start_navigation", "false"), ("request_id", "../route"),
               ("waypoints", [raw["destination"]] * 9), ("destination", {"longitude": True, "latitude": 1}),
               ("destination", {"longitude": float("nan"), "latitude": 1}),
               ("destination", {"longitude": 181, "latitude": 1}),
               ("destination", {"longitude": 1, "latitude": 1, "name": "x" * 257}),
               ("destination", {"longitude": 1, "latitude": 1, "is_mock": True})]
        with patch.object(reader, "_target_adb", side_effect=AssertionError("invalid input reached ADB")), \
             patch.object(reader, "_target_find_serial", side_effect=AssertionError("invalid input reached discovery")):
            for field, value in bad:
                item = copy.deepcopy(raw); item[field] = value
                with self.subTest(field=field), self.assertRaises((ValueError, TypeError)):
                    normalized = target.normalize_request(item)
                    reader._submit_navigation_target("phone", normalized)

    def test_new_target_ack_and_independent_readback(self):
        req = request()
        adb, calls = self.transport(req)
        with patch.object(reader, "_target_adb", adb), patch.object(reader, "time", self.clock):
            actual = reader.set_navigation_target("phone", req["destination"], req["waypoints"], request_id=req["request_id"])
        self.assertTrue(actual["ok"] and actual["accepted"] and actual["confirmed"] and actual["current_target_matches"])
        self.assertEqual(actual["navigation_state"], "idle")
        self.assertFalse(actual["start_requested"])
        self.assertEqual(sum(args[:2] == ["am", "start"] for args in calls), 1)
        self.assertTrue(any(args[-1] == "files/navigation.json" for args in calls))
        self.assertNotIn("force-stop", repr(calls))

    def test_same_id_same_receipt_never_resends_or_reapplies(self):
        req = request()
        adb, calls = self.transport(req, preexisting=True)
        with patch.object(reader, "_target_adb", adb), patch.object(reader, "time", self.clock):
            actual = reader._submit_navigation_target("phone", req)
        self.assertTrue(actual["ok"] and actual["replayed"])
        self.assertFalse(any(args[:2] == ["am", "start"] for args in calls))

    def test_conflicting_request_keeps_original_target_and_receipt(self):
        old = request()
        new = request(destination={"longitude": 117, "latitude": 40, "name": "Different"})
        adb, calls = self.transport(new, preexisting=True, ack=receipt(old), snapshot=current(old))
        with patch.object(reader, "_target_adb", adb), patch.object(reader, "time", self.clock):
            actual = reader._submit_navigation_target("phone", new)
        self.assertEqual(actual["outcome"], "request_conflict")
        self.assertFalse(actual["accepted"] or actual["confirmed"])
        self.assertEqual(actual["current_target"]["destination"], old["destination"])
        self.assertFalse(any(args[:2] == ["am", "start"] for args in calls))

    def test_historical_receipt_does_not_confirm_another_current_session_or_goal(self):
        req = request()
        for change in [{"target_request_id": "another"}, {"session_id": "session_2"}, {"target_waypoints": list(reversed(req["waypoints"]))}]:
            self.now = 0
            adb, calls = self.transport(req, preexisting=True, snapshot=current(req, **change))
            with patch.object(reader, "_target_adb", adb), patch.object(reader, "time", self.clock):
                actual = reader._submit_navigation_target("phone", req)
            self.assertTrue(actual["accepted"] and actual["receipt_received"])
            self.assertFalse(actual["ok"] or actual["confirmed"] or actual["current_target_matches"])
            self.assertEqual(actual["outcome"], "unknown")
            self.assertFalse(any(args[:2] == ["am", "start"] for args in calls))

    def test_ack_timeout_and_pending_receipt_are_unknown_without_automatic_retry(self):
        for pending in [False, True]:
            self.now = 0
            req = request()
            adb, calls = self.transport(req, preexisting=pending, ack=receipt(req, "unknown"), never_ack=not pending)
            with patch.object(reader, "_target_adb", adb), patch.object(reader, "time", self.clock):
                actual = reader._submit_navigation_target("phone", req)
            self.assertEqual(actual["outcome"], "unknown")
            self.assertIsNone(actual["accepted"])
            self.assertFalse(actual["automatic_retry"] or actual["confirmed"])
            self.assertLessEqual(sum(args[:2] == ["am", "start"] for args in calls), 1)
            self.assertLessEqual(self.now, 14.5)

    def test_start_requested_is_not_route_ready_and_clear_has_its_own_id(self):
        for req in [request(start_navigation=True), request(action="clear", destination=None, waypoints=[])]:
            self.now = 0
            adb, _ = self.transport(req)
            with patch.object(reader, "_target_adb", adb), patch.object(reader, "time", self.clock):
                actual = reader._submit_navigation_target("phone", req)
            self.assertTrue(actual["confirmed"])
            if req["action"] == "set":
                self.assertEqual(actual["navigation_state"], "waiting_location")
                self.assertTrue(actual["start_requested"])
            else:
                self.assertEqual(actual["current_target"]["target_request_id"], req["request_id"])
                self.assertIsNone(actual["current_target"]["destination"])

    def test_receipt_validation_and_unknown_fields_cannot_leak(self):
        req = request()
        ack = receipt(req); ack.update(api_key="never-output", request_url="https://secret.example")
        clean = target.validate_receipt(ack, req["request_id"])
        self.assertNotIn("never-output", json.dumps(clean))
        for field, value in [("request_id", "different"), ("request_hash", "bad"), ("accepted", "true"), ("coordinate_system", "wgs84")]:
            invalid = copy.deepcopy(ack); invalid[field] = value
            with self.assertRaises((ValueError, TypeError)):
                target.validate_receipt(invalid, req["request_id"])

    def test_shell_quoting_preserves_full_json_as_one_argument(self):
        req = request(destination={"longitude": 116.32, "latitude": 39.91, "name": " Gate'; $(do_not_execute) "})
        adb, calls = self.transport(req)
        commands = []
        def run(args, **kwargs):
            self.assertEqual(args[:4], ["adb", "-s", "phone", "shell"])
            self.assertLessEqual(kwargs["timeout"], 1)
            commands.append(args[-1])
            return adb("phone", shlex.split(args[-1]), 14.5)
        with patch.object(reader, "_run", run), patch.object(reader, "time", self.clock):
            actual = reader._submit_navigation_target("phone", req)
        self.assertTrue(actual["confirmed"])
        command = next(item for item in commands if "target_command_json" in item)
        self.assertEqual(json.loads(shlex.split(command)[-1])["destination"]["name"], "Gate'; $(do_not_execute)")

    def test_stdin_is_set_only_bounded_and_exclusive_without_changing_default_read(self):
        req = request()
        capture = io.StringIO()
        with patch.object(reader.sys, "stdin", SimpleNamespace(buffer=io.BytesIO(json.dumps(req).encode()))), \
             patch.object(reader.sys, "stdout", capture), patch.object(reader, "_submit_navigation_target", return_value={"ok": True}) as submit:
            self.assertEqual(reader.main(["--target-request-stdin"]), 0)
        submit.assert_called_once_with(None, req)
        for body in [json.dumps(request(action="clear", destination=None, waypoints=[])).encode(),
                     b"x" * (target.MAX_REQUEST_BYTES + 1), b"[" * 2000 + b"]" * 2000]:
            with patch.object(reader.sys, "stdin", SimpleNamespace(buffer=io.BytesIO(body))), patch.object(reader.sys, "stdout", io.StringIO()), \
                 patch.object(reader, "_submit_navigation_target", side_effect=AssertionError("invalid stdin applied")):
                self.assertEqual(reader.main(["--target-request-stdin"]), 1)
        with patch.object(reader, "read_navigation", return_value={"status": "waiting"}) as read, \
             patch.object(reader, "_submit_navigation_target", side_effect=AssertionError("default read wrote target")), \
             patch.object(reader.sys, "stdout", io.StringIO()):
            self.assertEqual(reader.main([]), 0)
        read.assert_called_once()

    def test_sensor_target_metadata_keeps_order_names_and_uuid_without_enabling_navigation(self):
        req = request(request_id="a" * 32)
        req["waypoints"][0]["name"] = "x" * 256
        clean = reader.sanitize_snapshot(current(req), 100.1)
        self.assertEqual(clean["target_request_id"], "a" * 32)
        self.assertEqual(clean["target_waypoints"], req["waypoints"])
        self.assertFalse(clean["ok"] or clean["navigable"])
        self.assertIsNone(clean["navigation"])


if __name__ == "__main__":
    unittest.main()
