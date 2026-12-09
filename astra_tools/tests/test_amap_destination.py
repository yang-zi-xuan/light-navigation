import unittest
from unittest.mock import Mock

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
        self.assertEqual(choices, [{"name": "图书馆", "coordinate_system": "gcj02", "latitude": 31.0, "longitude": 121.0}])
        self.assertIsNone(amap._choices(xml, "other"))
        self.assertIsNone(amap._choices(xml.replace(title, ""), "org.robotworkspace.phonegps"))

    def test_unlisted_gate_never_selects_library_or_parking(self):
        from unittest.mock import patch
        reader = Mock()
        reader._target_receipt.return_value = ("missing", None)
        with patch.object(amap, "_search", return_value=([{"name": "图书馆"}, {"name": "图书馆停车场"}], None)):
            result = amap._set_locked(reader, "phone", "图书馆北门", "req")
        self.assertEqual(result["reason"], "ambiguous_destination")
        reader.set_navigation_target.assert_not_called()

    def test_duplicate_name_with_distinct_pois_needs_clarification(self):
        from unittest.mock import patch
        reader = Mock()
        reader._target_receipt.return_value = ("missing", None)
        with patch.object(amap, "_search", return_value=([{"name": "图书馆", "longitude": 1},
                                                          {"name": "图书馆", "longitude": 2}], None)):
            self.assertFalse(amap._set_locked(reader, "phone", "图书馆", "req")["ok"])
        reader.set_navigation_target.assert_not_called()

    def test_unique_poi_returns_correlated_readback_without_coordinates(self):
        from unittest.mock import patch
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
        from unittest.mock import patch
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
