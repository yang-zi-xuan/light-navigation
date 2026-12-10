import unittest
from unittest.mock import Mock, patch

from agent_harness import amap_destination as amap


def row(name, coordinate):
    return ('<node package="org.robotworkspace.phonegps" resource-id="android:id/text1" '
            'text="%s&#10;address&#10;%s"/>' % (name, coordinate))


class AmapDestinationTests(unittest.TestCase):
    def test_only_verified_choice_dialog_and_valid_points(self):
        title = '<node package="org.robotworkspace.phonegps" resource-id="android:id/alertTitle" text="确认目的地（GCJ02）"/>'
        point = row("图书馆", "121,31")
        xml = "<hierarchy>" + title + point * 2 + row("bad", "NaN,31") + "</hierarchy>trailer"
        choices = amap._choices(xml, "org.robotworkspace.phonegps")
        self.assertEqual(choices, ([{"name": "图书馆", "address": "address", "coordinate_system": "gcj02",
                                     "latitude": 31.0, "longitude": 121.0}], None))
        self.assertIsNone(amap._choices(xml, "other"))
        self.assertIsNone(amap._choices(xml.replace(title, ""), "org.robotworkspace.phonegps"))

    def test_unlisted_gate_never_selects_library_or_parking(self):
        reader = Mock()
        reader.read_navigation.return_value = {"state": "navigating", "destination": {"name": "other"}}
        reader._target_receipt.return_value = ("missing", None)
        with patch.object(amap, "_search", return_value=([{"name": "图书馆"}, {"name": "图书馆停车场"}], None)):
            result = amap._set_locked(reader, "phone", "图书馆北门", "req")
        self.assertEqual(result["reason"], "ambiguous_destination")
        self.assertTrue(result["previous_phone_route_may_be_paused"])
        reader.set_navigation_target.assert_not_called()

    def test_duplicate_name_with_distinct_pois_needs_clarification(self):
        reader = Mock()
        reader._target_receipt.return_value = ("missing", None)
        points = [{"name": "图书馆", "address": "东路", "longitude": 1, "latitude": 1},
                  {"name": "图书馆", "address": "西路", "longitude": 2, "latitude": 1}]
        reader.set_navigation_target.return_value = {"ok": False, "reason": "unconfirmed_destination"}
        with patch.object(amap, "_search", return_value=(points, None)):
            ambiguous = amap._set_locked(reader, "phone", "图书馆", "req")
            self.assertFalse(ambiguous["ok"])
            reader.set_navigation_target.assert_not_called()
            self.assertIn("西路", ambiguous["candidates"][1])
            amap._set_locked(reader, "phone", ambiguous["candidates"][1], "req2")
            reader.set_navigation_target.assert_called_once_with(
                "phone", {"name": "图书馆", "longitude": 2, "latitude": 1}, start_navigation=True, request_id="req2")

    def test_unique_poi_returns_correlated_readback_without_coordinates(self):
        reader = Mock()
        reader._target_receipt.return_value = ("missing", None)
        current = {"navigation_state": "waiting_location", "session_id": "android", "target_request_id": "req"}
        reader.set_navigation_target.return_value = {"ok": True, "confirmed": True, "current_target": current}
        point = {"name": "图书馆", "longitude": 121, "latitude": 31, "coordinate_system": "gcj02"}
        with patch.object(amap, "_search", return_value=([point], None)):
            result = amap._set_locked(reader, "phone", "图书馆", "req")
        reader.set_navigation_target.assert_called_once_with("phone", point, start_navigation=True, request_id="req")
        self.assertEqual(result, {"ok": True, "destination": "图书馆", "state": "waiting_location",
                                  "session_id": "android", "target_request_id": "req"})

    def test_retry_does_not_reopen_phone_search_or_apply_different_name(self):
        reader = Mock()
        reader._target_receipt.return_value = ("present", {"start_requested": True, "destination": {"name": "图书馆"}})
        reader.set_navigation_target.return_value = {"ok": False, "reason": "current_target_mismatch"}
        with patch.object(amap, "_search", side_effect=AssertionError):
            self.assertEqual(amap._set_locked(reader, "phone", "图书馆", "req")["reason"], "current_target_mismatch")
            self.assertEqual(amap._set_locked(reader, "phone", "北门", "req")["reason"], "request_id_reused")

    def test_invalid_input_never_accesses_phone(self):
        for name in ("", 1, "北门\nstart", "x" * 201):
            self.assertEqual(amap.set_amap_destination(name)["reason"], "invalid_destination")
        self.assertEqual(amap.set_amap_destination("北门", request_id="a/b")["reason"], "invalid_request_id")

    def test_locked_or_screen_off_does_not_open_search(self):
        reader = Mock()
        for power, policy, error in (("mWakefulness=Asleep", "", "phone_screen_off"),
                                     ("mWakefulness=Awake", "  showing=true\n", "phone_locked")):
            reader._shell.side_effect = [Mock(stdout=power), Mock(stdout=policy)]
            self.assertEqual(amap._search(reader, "phone", "图书馆", "req"), (None, error))
            reader._run.assert_not_called()

    def test_scroll_collects_distinct_results_from_all_pages(self):
        points = [{"name": "图书馆", "address": "", "longitude": 1, "latitude": num} for num in (1, 2)]
        reader = Mock()
        with patch.object(amap, "_dialog", side_effect=[(points, (1, 2, 3, 8)), (points, (1, 2, 3, 8))]):
            merged = amap._all_choices(reader, "phone", (points[:1], (1, 2, 3, 8)))
        self.assertEqual(merged, points)

    def test_read_saved_plan_without_live_guidance(self):
        version = "a" * 64
        reader = amap._phone_reader()
        active = {"state": "waiting_location", "destination": {"name": "图书馆"},
                  "route_id": "route", "route_version": version, "navigation": None}
        action = {"instruction": "向北步行", "distance_m": 30}
        saved = {"route_id": "route", "route_version": version, "walking": {
            "actions": [action] * 15, "distance_m": 450, "duration_s": 340, "path": [[120, 30]]}}
        with patch.object(amap, "_phone_reader", return_value=reader), \
                patch.dict(amap.os.environ, {"ANDROID_SERIAL": "phone"}), \
                patch.object(reader, "find_serial", return_value="phone") as select, \
                patch.object(reader, "export_route", return_value=saved) as export, \
                patch.object(reader, "read_navigation", return_value=active):
            plan = amap.read_walking_plan("route", version)
            self.assertEqual(plan, {"distance_m": 450, "duration_s": 340, "duration_text": "5分40秒", "step_count": 15,
                                    "steps": [action] * 12})
            select.assert_called_once_with("phone")
            export.assert_called_once_with("phone", "route")
            active["route_id"] = "new_route"
            self.assertIsNone(amap.read_walking_plan("route", version))
            active["route_id"] = "route"
            active["state"] = "stopped"
            self.assertIsNone(amap.read_walking_plan("route", version))
            active["state"] = "waiting_location"
            saved["route_version"] = "b" * 64
            self.assertIsNone(amap.read_walking_plan("route", version))
            export.side_effect = reader.NavigationError("disconnected")
            self.assertIsNone(amap.read_walking_plan("route", version))

    def test_unbound_destination_does_not_read_saved_routes(self):
        with patch.object(amap, "_phone_reader", side_effect=AssertionError):
            self.assertIsNone(amap.read_walking_plan(None, None))
            self.assertIsNone(amap.read_walking_plan("../route", "a" * 64))
            self.assertIsNone(amap.read_walking_plan("route", "unknown"))
