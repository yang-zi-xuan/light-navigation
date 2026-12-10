import copy
import json
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

from agent_harness.phone_navigation import instruction_with_amap, navigation_observation, navigation_record_from_message
from agent_harness.phone_navigation import spoken_walking_guidance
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


def entry_snapshot(distance=41.0, bearing=36.0):
    phone = snapshot()
    phone["target_request_id"] = "goal"
    phone["compass"] = {"axis": "rear_camera", "reference": "true_north", "heading_deg": 90,
                        "age_seconds": .2, "accuracy": 3}
    phone["navigation"].update(phase="approaching_route", entry_distance_m=distance, entry_bearing_deg=bearing,
                               instruction=f"接近高德步行路线起点（直线约{distance:g}米，按现场可通行路径接入）",
                               remaining_distance_m=None, remaining_duration_s=None, step_index=None,
                               distance_to_next_turn_m=None)
    return phone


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
    def test_zero_metre_junction_uses_outgoing_geometry_and_current_compass(self):
        # 11号 15:52:56，传入路段向东43米左转，实际下一段起始切向正北。
        phone = snapshot()
        phone["target_request_id"] = "library"
        phone["compass"] = {"axis": "rear_camera", "reference": "true_north", "heading_deg": 358,
                            "accuracy": 3, "age_seconds": .5}
        nav = phone["navigation"]
        nav.update(instruction="向东步行43米左转", action="左转", distance_to_next_turn_m=0,
                   step_index=0, step_count=4, next_step_index=1, next_step_bearing_deg=0,
                   next_step_instruction="沿詹天佑路步行52米右转")
        for i, heading, expected in [(0,358,"向机身前方"),(1,90,"向左转约90度"),(2,270,"向右转约90度")]:
            nav.update(step_index=i, next_step_index=i+1)
            phone["compass"]["heading_deg"] = heading
            view = navigation_observation(record(phone), TOPIC)
            spoken = spoken_walking_guidance(view)["guidance"]
            self.assertEqual(spoken["step_number"], i+1)
            self.assertIn(expected, spoken["instruction"])
            for target in ("library", None):
                text, details = instruction_with_amap("去图书馆", True, lambda: view, target)
                self.assertIn(spoken["instruction"], text)
                self.assertNotIn("步行0米", text)
                self.assertNotIn("转弯", text)
                self.assertNotIn("52米右转", text)
                self.assertEqual(details["phase"], "junction")
                self.assertEqual(details["map_bearing_deg"], 0)
                self.assertEqual(details["map_instruction"], nav["instruction"])
                self.assertEqual(details["bearing_basis"], "next_step_departure")
        self.assertEqual(instruction_with_amap("目标", True, lambda: view, "other")[1]["state"], "target_mismatch")

    def test_later_bound_rounds_only_send_the_current_guidance(self):
        for phone in (entry_snapshot(), dict(snapshot(), target_request_id="goal")):
            view = navigation_observation(record(phone), TOPIC)
            read = lambda: view
            task = "去图书馆"
            first, first_info = instruction_with_amap(task, True, read, "goal")
            later, later_info = instruction_with_amap(task, True, read, "goal", include_task=False)
            self.assertTrue(later_info["applied"])
            self.assertEqual(first_info, later_info)
            self.assertEqual(first, later + "\n总任务：" + task)
            self.assertNotIn(task, later)
            self.assertIn(task, instruction_with_amap(task, True, read, include_task=False)[0])
            self.assertEqual(instruction_with_amap(task, False, read, "goal", include_task=False)[0], task)

    def test_junction_fallback_late_actions_unknown_bearing_and_final_segment(self):
        phone = snapshot()
        phone["target_request_id"] = "goal"
        nav = phone["navigation"]
        nav.update(instruction="向东步行43米左转", action="左转", distance_to_next_turn_m=0,
                   next_step_index=1, next_step_instruction="穿过人行横道后向北步行20米")
        def result():
            return instruction_with_amap("去图书馆", True, lambda: navigation_observation(record(phone), TOPIC), "goal")
        message, info = result()
        self.assertIn("以原路线进入路口的方向为基准", message)
        self.assertNotIn("map_bearing_deg", info)
        nav.update(next_step_index=2, next_step_bearing_deg=180)
        self.assertNotIn("next_step_index", result()[1])  # wrong or stale index
        nav.update(next_step_index=1, next_step_instruction="向北步行20米", next_step_bearing_deg=361)
        self.assertEqual(result()[1]["state"], "waiting_heading")
        phone["compass"] = {"axis": "rear_camera", "reference": "true_north", "heading_deg": 359,
                            "accuracy": 3, "age_seconds": .2}
        nav.update(action="上台阶", assistant_action="通过人行横道")
        message, info = result()
        self.assertIn("向机身前方", message)
        self.assertIn("上台阶", message)
        self.assertIn("通过人行横道", message)
        nav.update(step_index=2, step_count=3, instruction="到达目的地")
        message, info = result()
        self.assertEqual(info["phase"], "final_step_end")
        self.assertNotIn("arrival_confirmed", info)
        self.assertNotIn("转", message)
        self.assertNotIn("0米", message)
        nav.update(step_index=1, next_step_index=2, next_step_instruction="", action="", assistant_action="",
                   instruction="行至路口")
        self.assertIn("确认下一段入口", result()[0])

    def test_model_gets_the_phone_entry_reference_until_it_reaches_the_route(self):
        for distance, bearing, angle in [(41, 36, -54), (29, 117, 27)]:
            phone = entry_snapshot(distance, bearing)
            view = navigation_observation(record(phone), TOPIC)
            self.assertTrue(view["navigable"])
            self.assertNotIn("remaining_distance_m", view["navigation"])
            for target in (None, "goal"):
                message, log = instruction_with_amap("去图书馆", True, lambda: view, target)
                self.assertTrue(log["applied"])
                self.assertEqual(log["phase"], "approaching_route")
                self.assertEqual(log["entry_distance_m"], distance)
                self.assertEqual(log["entry_body_bearing_deg"], angle)
                self.assertIn(phone["navigation"]["instruction"], message)
                self.assertIn(f"{angle}°", message)
                self.assertIn("根据画面选择可通行的接入路径", message)
                self.assertNotIn("向前步行", message)
                self.assertNotIn("step_index", log)
                self.assertNotIn("remaining_distance_m", log)
                self.assertNotIn("distance_to_next_turn_m", log)
        phone = snapshot()
        phone["target_request_id"] = "goal"
        text, log = instruction_with_amap("去图书馆", True, lambda: navigation_observation(record(phone), TOPIC), "goal")
        self.assertEqual(log["step_index"], 0)
        self.assertNotIn("接入步行路线起点", text)

    def test_route_entry_respects_fix_target_heading_and_disabled_flag(self):
        phone = entry_snapshot()
        def view():
            return navigation_observation(record(phone), TOPIC)
        self.assertEqual(instruction_with_amap("去图书馆", False, view)[0], "去图书馆")
        self.assertEqual(instruction_with_amap("去图书馆", True, view, "another")[1]["state"], "target_mismatch")
        phone["compass"]["reference"] = "magnetic_north"
        self.assertEqual(instruction_with_amap("去图书馆", True, view, "goal")[1]["state"], "waiting_heading")
        text, info = instruction_with_amap("去图书馆", True, view)
        self.assertIn(phone["navigation"]["instruction"], text)
        self.assertNotIn("entry_body_bearing_deg", info)
        phone["effective_location_age_seconds"] = 10
        self.assertFalse(instruction_with_amap("去图书馆", True, view)[1]["applied"])
        for key, bad in [("entry_distance_m", -1), ("entry_bearing_deg", 360),
                         ("next_waypoint", None), ("instruction", "")]:
            with self.subTest(key=key):
                phone = entry_snapshot()
                phone["navigation"][key] = bad
                self.assertFalse(view()["navigable"])

    def test_model_input_contains_only_the_current_step(self):
        payload = snapshot()
        payload.update(route_name="secret route name", route_id="secret_route_id", route_version="a"*64,
                       web_service_api_key="secret key")
        payload["navigation"]["waypoint_history"] = ["private waypoint"]
        def current():
            return navigation_observation(record(payload), TOPIC)
        instruction, guidance = instruction_with_amap("去门口", True, current)
        self.assertEqual(instruction, "去门口\n高德步行导航当前路段：向前行走后右转（距本路段终点约 25 米）")
        self.assertAlmostEqual(guidance.pop("location_age_s"), .2, delta=.05)
        fix = guidance.pop("map_fix")
        self.assertAlmostEqual(fix["age_s"], .2, delta=.05)
        self.assertEqual(fix["latitude"], payload["map_location"]["latitude"])
        self.assertEqual(fix["coordinate_system"], "gcj02")
        self.assertEqual(guidance.pop("phone_seq"), payload["seq"])
        self.assertEqual(guidance.pop("route_version"), payload["route_version"])
        self.assertEqual(guidance, dict(enabled=True, applied=True, state="navigating",
                                       source="amap_web_walking", step_index=0, step_count=3,
                                       remaining_distance_m=125, distance_to_next_turn_m=25))
        payload["navigation"].update(instruction="", action="左转", assistant_action="上台阶",
                                     distance_to_next_turn_m=None, step_index=1)
        instruction, guidance = instruction_with_amap("去门口", True, current)
        self.assertEqual(instruction, "去门口\n高德步行导航当前路段：左转，上台阶")
        self.assertEqual(guidance["step_index"], 1)

    def test_heading_is_clockwise_from_north_and_does_not_change_junction_turn(self):
        cases = [(0, "向东", "向右转，再"), (90, "向西", "掉头，再"), (180, "向东", "向左转，再"),
                 (359, "向正北方向", "向前"), (45, "朝东南方向", "向右转，再"),
                 (315, "向北", "转向右前方，再")]
        for heading, map_word, body_word in cases:
            with self.subTest(heading=heading, word=map_word):
                payload = snapshot()
                payload["navigation"]["instruction"] = "沿西湖路" + map_word + "步行45米右转"
                payload["compass"] = {"axis": "rear_camera", "heading_deg": heading, "age_seconds": .1,
                                      "reference": "true_north", "accuracy": 3}
                text, log = instruction_with_amap("去图书馆", True, lambda: navigation_observation(record(payload), TOPIC))
                self.assertIn("沿西湖路" + body_word + "步行45米后右转", text)
                self.assertTrue(log["body_relative"])
                self.assertEqual(log["map_instruction"], payload["navigation"]["instruction"])

    def test_compass_fallback_and_landmark_names(self):
        compass = {"axis": "rear_camera", "heading_deg": 90, "age_seconds": .1,
                   "reference": "true_north", "accuracy": 3}
        for text, fields in [("向北步行20米", {"age_seconds": 8}), ("向北步行20米", {"accuracy": 0}),
                             ("向北步行20米", {"reference": "magnetic_north"}),
                             ("沿向东路直行到西门", {}), ("左转后向东步行20米", {})]:
            with self.subTest(text=text, fields=fields):
                payload = snapshot()
                payload.update(compass={**compass, **fields})
                payload["navigation"]["instruction"] = text
                result, log = instruction_with_amap("任务", True, lambda: navigation_observation(record(payload), TOPIC))
                self.assertIn(text, result)
                self.assertFalse(log.get("body_relative", False))

    def test_unusable_or_disabled_guidance_preserves_exact_task(self):
        task = "Follow the path."
        missing_step = snapshot()
        missing_step["navigation"].update(instruction=" ", action="", assistant_action="")
        def unavailable():
            raise OSError("sensor unavailable")
        for enabled, reader, state in (
                (False, lambda: self.fail("disabled guidance read the sensor"), "disabled"),
                (True, None, "unavailable"),
                (True, unavailable, "read_error"),
                (True, lambda: navigation_observation(record(dict(snapshot(), state="arrived")), TOPIC), "arrived"),
                (True, lambda: navigation_observation(record(dict(snapshot(), state="off_route")), TOPIC), "off_route"),
                (True, lambda: navigation_observation(record(dict(snapshot(), snapshot_age_seconds=60)), TOPIC), "stale"),
                (True, lambda: navigation_observation(record(missing_step), TOPIC), "missing_step_text")):
            with self.subTest(state=state):
                instruction, info = instruction_with_amap(task, enabled, reader)
                self.assertEqual(instruction, task)
                self.assertEqual({key: info[key] for key in ("enabled", "applied", "state")},
                                 dict(enabled=enabled, applied=False, state=state))
                if state in {"disabled", "unavailable", "read_error"}:
                    self.assertNotIn("map_fix", info)
                else:
                    self.assertEqual(info["map_fix"]["coordinate_system"], "gcj02")

    def test_voice_destination_must_match_phone_receipt(self):
        for request_id in ("old", "", None, "current"):
            payload = dict(snapshot(), target_request_id=request_id)
            text, guidance = instruction_with_amap("去门口", True, lambda: navigation_observation(record(payload), TOPIC),
                                                   target_request_id="current")
            if request_id == "current":
                self.assertTrue(guidance["applied"])
                self.assertIn("右转", text)
            else:
                self.assertEqual(text, "去门口")
                self.assertEqual(guidance["state"], "target_mismatch")

    def test_only_fresh_confirmed_arrival_of_bound_destination_can_finish(self):
        for target, age, ok, state in [
                ("new", .1, True, "arrived"), ("old", .1, True, "target_mismatch"),
                (None, .1, True, "target_mismatch"), ("new", 6, True, "unconfirmed_arrival"),
                ("new", .1, False, "unconfirmed_arrival")]:
            with self.subTest(target=target, age=age, ok=ok):
                phone = dict(snapshot(), state="arrived", target_request_id=target,
                             effective_location_age_seconds=age, ok=ok, navigable=False)
                text, meta = instruction_with_amap(
                    "去图书馆", True, lambda: navigation_observation(record(phone), TOPIC), "new")
                self.assertEqual(text, "去图书馆")
                self.assertEqual(meta["state"], state)
                self.assertFalse(meta["applied"])
                self.assertEqual(meta.get("arrival_confirmed", False), state == "arrived")

    def test_bound_cardinal_step_waits_for_valid_heading_and_keeps_the_turn_at_the_junction(self):
        phone = dict(snapshot(), target_request_id="library")
        phone["navigation"]["instruction"] = "向西步行68米右转"
        compass = dict(axis="rear_camera", heading_deg=90, reference="true_north", age_seconds=.2, accuracy=3)
        current = lambda: navigation_observation(record(phone), TOPIC)
        for data, heading_status in [
                (None, "unavailable"), (dict(compass, age_seconds=4), "stale"),
                (dict(compass, reference="magnetic_north"), "magnetic_north_only")]:
            with self.subTest(heading_status=heading_status):
                phone["compass"] = data
                text, meta = instruction_with_amap("去图书馆", True, current, "library")
                self.assertEqual(text, "去图书馆")
                self.assertEqual(meta["state"], "waiting_heading")
                self.assertEqual(meta["heading_status"], heading_status)
                self.assertFalse(meta["applied"])
                self.assertEqual(meta["map_bearing_deg"], 270)
        phone["compass"] = compass
        text, meta = instruction_with_amap("去图书馆", True, current, "library")
        self.assertEqual(text, "掉头，再向前步行25米，在路口右转。\n总任务：去图书馆")
        self.assertEqual(meta["map_instruction"], "向西步行68米右转")
        self.assertTrue(meta["applied"])
        phone["navigation"]["instruction"] = "穿过人行横道后左转"
        phone["compass"] = None
        self.assertTrue(instruction_with_amap("去图书馆", True, current, "library")[1]["applied"])

    def test_bound_task_puts_immediate_signed_turn_first_and_keeps_road_and_user_constraints(self):
        phone = dict(snapshot(), target_request_id="library")
        phone["compass"] = {"axis": "rear_camera", "heading_deg": 138, "age_seconds": .2,
                            "reference": "true_north", "accuracy": 3}
        phone["navigation"].update(instruction="沿西湖路向西步行125米右转", distance_to_next_turn_m=75)
        task = "沿步道到图书馆，并一直留在人行道上"
        read = lambda: navigation_observation(record(phone), TOPIC)
        text, meta = instruction_with_amap(task, True, read, "library")
        self.assertEqual(text, "向右转约132度，再沿西湖路向前步行75米，在路口右转。\n总任务：" + task)
        self.assertEqual(meta["turn_deg_clockwise"], 132)
        phone["compass"]["heading_deg"] = 310
        text, _ = instruction_with_amap(task, True, read, "library")
        self.assertTrue(text.startswith("向左转约40度"))
        phone["navigation"].update(instruction="穿过人行横道后步行125米左转", distance_to_next_turn_m=3)
        text, _ = instruction_with_amap(task, True, read, "library")
        self.assertEqual(text, "穿过人行横道后步行3米左转\n总任务：" + task)

    def test_standalone_preview_reads_same_route_contract_as_live_bridge(self):
        from agent_harness.config import Settings
        from agent_harness.lightnav_preview import attach_phone_navigation
        node = Mock()
        with patch.dict("sys.modules", {"std_msgs.msg": SimpleNamespace(String=object)}):
            preview_route = attach_phone_navigation(node)
        self.assertEqual(node.create_subscription.call_count, 1)
        _, topic, ingest, _ = node.create_subscription.call_args.args
        self.assertEqual(topic, Settings().phone_navigation_topic)
        live = NavigationBuffer()
        self.assertEqual(preview_route()["state"], "unavailable")
        for state in ("navigating", "stopped"):
            message = SimpleNamespace(data=json.dumps(dict(snapshot(), state=state)))
            with patch("time.monotonic_ns", return_value=1_000_000_000):
                live._phone_navigation_cb(message)
                ingest(message)
                self.assertEqual(instruction_with_amap("goal", True, live.phone_navigation),
                                 instruction_with_amap("goal", True, preview_route))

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


if __name__ == "__main__":
    unittest.main()
