import copy
import json
import unittest
from types import SimpleNamespace as NS

from agent_harness.pocket_search import pocket_observations, pocket_observation_text


def metadata(pan=30, stamp=1002, resolution="hd"):
    streams = ("low", "hd") if resolution == "both" else (resolution,)
    return {
        "sensor": "pocket3_observation", "ok": True, "resolution": resolution,
        "requested_position": {"pan_deg": pan, "tilt_deg": 0},
        "reported_position": {"pan_deg": pan + .1, "tilt_deg": 0, "zoom_ratio": 1},
        "state_confirmed_at_unix_ns": 1000,
        "images": {stream: {"ok": True, "fresh": True, "post_aim_frame": True, "stamp_ns": stamp}
                   for stream in streams},
    }


def content(data):
    return [{"type": "text", "text": json.dumps(data)},
            {"type": "image", "image_url": "data:image/jpeg;base64,not-for-memory"}]


class PocketSearchRecordsTests(unittest.TestCase):
    def test_normalized_and_native_mcp_wrappers_keep_one_small_record(self):
        data = metadata()
        for output in (content(data), NS(content=[NS(type="text", text=json.dumps(data))]),
                       {"output": content(data)}, json.dumps(data)):
            with self.subTest(output=type(output).__name__):
                records = pocket_observations([("sensors.observe_pocket3_at", output),
                                               ("sensors.observe_pocket3_at", {"content": content(data)})])
                self.assertEqual(len(records), 1)
                record = records[0]
                self.assertTrue(record["ok"])
                self.assertEqual(record["reported_position"], {"pan_deg": 30.1, "tilt_deg": 0})
                self.assertEqual(record["stamp_ns"], 1002)
                text = pocket_observation_text(records)
                self.assertIn("reported_position", text)
                self.assertNotIn("data:image", text)
                self.assertNotIn("zoom_ratio", text)

    def test_both_requires_every_requested_new_frame(self):
        for change in ("missing", "stale", "not_post_aim", "old_stamp", "boolean_stamp", "failed"):
            with self.subTest(change=change):
                data = metadata(resolution="both")
                if change == "missing":
                    del data["images"]["low"]
                elif change == "stale":
                    data["images"]["low"]["fresh"] = False
                elif change == "not_post_aim":
                    data["images"]["low"]["post_aim_frame"] = False
                elif change == "old_stamp":
                    data["images"]["low"]["stamp_ns"] = 999
                elif change == "boolean_stamp":
                    data["images"]["low"]["stamp_ns"] = True
                else:
                    data["ok"] = False
                record = pocket_observations([("observe_pocket3_at", content(data))])[0]
                self.assertFalse(record["ok"])
                self.assertIsNone(record["stamp_ns"])

    def test_malformed_angles_and_resolution_cannot_count_as_progress(self):
        original = metadata()
        for key, value in (("pan_deg", True), ("pan_deg", float("nan")),
                           ("tilt_deg", "30"), ("tilt_deg", 10 ** 1000)):
            data = copy.deepcopy(original)
            data["reported_position"][key] = value
            self.assertFalse(pocket_observations([("observe_pocket3_at", content(data))])[0]["ok"])
        data = metadata()
        data["resolution"] = {}
        self.assertFalse(pocket_observations([("observe_pocket3_at", content(data))])[0]["ok"])

    def test_other_tools_and_invalid_outputs_do_not_invent_a_view(self):
        self.assertEqual(pocket_observations([
            ("observe_phone_image", content(metadata())),
            ("observe_pocket3_at", None), ("observe_pocket3_at", "not json"),
            ("observe_pocket3_at", {"type": "image", "text": json.dumps(metadata())}),
        ]), [])
        self.assertEqual(pocket_observation_text([]), "")

    def test_failure_keeps_angles_and_bounded_error(self):
        data = metadata()
        data.update(ok=False, error="camera disconnected " * 100)
        record = pocket_observations([("observe_pocket3_at", content(data))])[0]
        self.assertFalse(record["ok"])
        self.assertEqual(record["requested_position"]["pan_deg"], 30)
        self.assertLessEqual(len(record["error"]), 160)

    def test_nanosecond_integer_ordering_is_not_rounded_to_float(self):
        data = metadata(stamp=1793500000000000001)
        data["state_confirmed_at_unix_ns"] = 1793500000000000000
        record = pocket_observations([("observe_pocket3_at", content(data))])[0]
        self.assertTrue(record["ok"])
        self.assertEqual(record["stamp_ns"], 1793500000000000001)
