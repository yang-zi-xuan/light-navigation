import json
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from agent_harness.navigation import NavigationSession
from agent_harness.ros_subscribers import RosSensorNode, gps_record_from_message
from agent_harness.trace_recorder import build_frame


def gps_message(status=0, stamp_ns=None, **fields):
    stamp = time.time_ns() if stamp_ns is None else stamp_ns
    values = dict(header=SimpleNamespace(frame_id="phone_gps", stamp=SimpleNamespace(sec=stamp // 10**9, nanosec=stamp % 10**9)),
                  status=SimpleNamespace(status=status, service=9), latitude=31.123, longitude=117.456,
                  altitude=25.0, position_covariance=[4.0, 0, 0, 0, 9.0, 0, 0, 0, 16.0], position_covariance_type=1)
    values.update(fields)
    return SimpleNamespace(**values)


class GpsBuffer:
    _gps_cb = RosSensorNode._gps_cb
    gps_fix = RosSensorNode.gps_fix
    snapshot = RosSensorNode.snapshot

    def __init__(self):
        self._lock = threading.Lock()
        self._sensors = {"phone_gps": None}
        self._rgb = None
        self.phone_gps_topic = "/sensors/phone/gps/fix"
        self.phone_gps_freshness_ms = 5000.0


class PhoneGpsTests(unittest.TestCase):
    def setUp(self):
        self.buffer = GpsBuffer()

    def test_valid_fix_preserves_all_navsatfix_fields(self):
        msg = gps_message()
        self.buffer._gps_cb(msg)
        fix = self.buffer.gps_fix()
        self.assertTrue(fix["ok"] and fix["has_fix"] and fix["fresh"])
        self.assertEqual((fix["latitude"], fix["longitude"], fix["altitude"]), (31.123, 117.456, 25.0))
        self.assertEqual(fix["header"]["stamp"]["nanosec"], msg.header.stamp.nanosec)
        self.assertEqual(fix["status"], {"status": 0, "service": 9})
        self.assertEqual(fix["service_names"], ["GPS", "GALILEO"])
        self.assertEqual(fix["position_covariance"], msg.position_covariance)
        self.assertEqual(fix["position_covariance_type"], 1)
        self.assertIn("fix_age_ms", fix)
        self.assertNotIn("provider", fix)
        json.dumps(fix, allow_nan=False)

    def test_no_message_does_not_break_snapshot(self):
        fix = self.buffer.gps_fix()
        self.assertFalse(fix["ok"] or fix["available"])
        self.assertIsNone(fix["latitude"])
        self.assertEqual(fix["error"], "No GPS message received")
        self.assertFalse(self.buffer.snapshot()["sensors"]["phone_gps"]["available"])

    def test_no_fix_immediately_replaces_an_old_valid_position(self):
        self.buffer._gps_cb(gps_message())
        self.assertTrue(self.buffer.gps_fix()["ok"])
        self.buffer._gps_cb(gps_message(status=-1, stamp_ns=0))
        fix = self.buffer.gps_fix()
        self.assertTrue(fix["available"])
        self.assertFalse(fix["ok"] or fix["has_fix"])
        self.assertEqual(fix["status_name"], "NO_FIX")
        self.assertIsNone(fix["latitude"])
        self.assertIsNone(fix["longitude"])
        self.assertIsNone(fix["altitude"])

    def test_both_receive_age_and_acquisition_age_are_checked(self):
        for source_old in (False, True):
            with self.subTest(source_old=source_old):
                stamp = time.time_ns() - (60_000_000_000 if source_old else 0)
                self.buffer._gps_cb(gps_message(stamp_ns=stamp))
                if not source_old:
                    self.buffer._sensors["phone_gps"]["receive_time_ns"] -= 60_000_000_000
                fix = self.buffer.gps_fix()
                self.assertTrue(fix["has_fix"])
                self.assertFalse(fix["ok"] or fix["fresh"])
                self.assertEqual(fix["error"], "GPS fix is stale")
                self.assertIsNone(fix["latitude"])
                self.assertFalse(self.buffer.snapshot()["sensors"]["phone_gps"]["ok"])

    def test_nonfinite_fields_are_json_safe_and_unknown_altitude_is_optional(self):
        self.buffer._gps_cb(gps_message(altitude=float("nan"), position_covariance=[float("nan")] * 9,
                                       position_covariance_type=0))
        fix = self.buffer.gps_fix()
        self.assertTrue(fix["ok"])
        self.assertIsNone(fix["altitude"])
        self.assertEqual(fix["position_covariance"], [None] * 9)
        self.assertEqual(fix["position_covariance_type"], 0)
        json.dumps(fix, allow_nan=False)
        self.buffer._gps_cb(gps_message(latitude=float("nan"), longitude=float("inf")))
        fix = self.buffer.gps_fix()
        self.assertFalse(fix["ok"])
        self.assertIsNone(fix["latitude"])
        json.dumps(fix, allow_nan=False)

    def test_out_of_range_coordinates_and_invalid_timestamps_are_not_usable(self):
        for msg in (gps_message(latitude=91), gps_message(longitude=-181),
                    gps_message(stamp_ns=0), gps_message(stamp_ns=time.time_ns() + 60_000_000_000)):
            self.buffer._gps_cb(msg)
            fix = self.buffer.gps_fix()
            self.assertFalse(fix["ok"])
            self.assertIsNone(fix["latitude"])


    def test_trace_keeps_gps_in_the_text_results(self):
        record = gps_record_from_message(gps_message(), self.buffer.phone_gps_topic)
        result = SimpleNamespace(new_items=[
            SimpleNamespace(type="tool_call_item", call_id="gps", tool_name="observe_phone_gps", raw_item={"arguments": "{}"}),
            SimpleNamespace(type="tool_call_output_item", call_id="gps", output=json.dumps(record)),
        ], final_output="")
        frame = build_frame(SimpleNamespace(name="VLN Navigator"), "前往门口", result)
        gps = next(s for s in frame.texts if s.name == "observe_phone_gps")
        self.assertEqual(gps.label, "手机 GPS")
        self.assertIn('"latitude"', gps.text)


if __name__ == "__main__":
    unittest.main()
