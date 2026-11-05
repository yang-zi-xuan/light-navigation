"""Offline post-decision visuals use frozen map evidence, not live sensors."""
import base64
import copy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from PIL import Image

from agent_harness import trace_goal_summary as summary
from agent_harness.lidar_goal_trace import MODEL_TARGET
from agent_harness.memory_store import MemoryStore


def png():
    output = io.BytesIO()
    Image.new("RGB", (960, 720), (30, 40, 50)).save(output, format="PNG")
    return output.getvalue()


def metadata(session="map-one", snapshot="snapshot-one"):
    return {"sensor": "lidar_map", "source_stream": "observe_lidar", "frame_id": "map",
            "map_session_id": session, "snapshot_id": snapshot, "view": "overview",
            "views": {"overview": {"xmin": -8.6, "xmax": 8.6, "ymin": -5.4, "ymax": 5.4,
                                   "pixels_per_metre": 50, "x_right": True, "y_up": True,
                                   "plot_rect": [60, 65, 920, 605]}},
            "pose": {"x": 0., "y": 0., "yaw": 0.},
            "observation_stamp_ns": 100000000000}


def frame(images=True):
    value = SimpleNamespace(index=3, cycle=3, image_requests=[], batch_calls=[], calls=[],
                            raw_record_ids=["rec-original-one", "rec-original-two"],
                            terminal={"kind": "goal", "arguments": {"x": 2., "y": 1., "reason": "向门口推进"},
                                      "receipt": {"ok": True, "accepted": True, "goal_id": "goal-new",
                                                  "map_session_id": "map-one", "accepted_stamp_ns": 104250000000}})
    if images:
        value.image_requests = [{"model_request": 2, "images": [{"image_id": "img-used-map",
                                  "image": png(), "metadata": metadata(), "origin": "new"}]}]
    return value


def archive_map(store, cycle, session="map-one", snapshot="archived-snapshot"):
    payload = png()
    record = store.add_record("tool_result", {"content": [
        {"type": "text", "text": json.dumps({"ok": True, **metadata(session, snapshot)})},
        {"type": "image", "mimeType": "image/png", "data": base64.b64encode(payload).decode()}]},
        cycle=cycle, source="observe_lidar")
    return store.get_record(record)["image_ids"][0]


class GoalSummaryIntegration(unittest.TestCase):
    def test_new_accepted_goal_is_visible_on_actual_input_and_is_not_arrival(self):
        value = frame()
        original = value.image_requests[0]["images"][0]["image"]
        result = summary.build_goal_visual(value)
        self.assertNotIn("error", result)
        detail = result["details"]
        self.assertEqual(detail["basemap_kind"], "model_input")
        self.assertEqual(detail["image_id"], "img-used-map")
        self.assertEqual(detail["model_request"], 2)
        self.assertEqual(detail["requested"], {"x": 2., "y": 1.})
        self.assertEqual(detail["goal_id"], "goal-new")
        self.assertTrue(detail["accepted"])
        self.assertFalse(detail["reached"])
        self.assertTrue(detail["accepted_is_not_arrival"])
        with Image.open(io.BytesIO(result["image"])) as image:
            self.assertEqual(image.getpixel((590, 285)), MODEL_TARGET)
        self.assertEqual(value.image_requests[0]["images"][0]["image"], original)
        self.assertNotEqual(result["image"], original)

    def test_error_answer_finish_and_rejected_goals_do_not_invent_new_targets(self):
        for kind in ("error", "answer", "finish", "interrupted"):
            with self.subTest(kind=kind):
                value = frame()
                value.terminal["kind"] = kind
                self.assertIsNone(summary.prepare_goal_visual(value))
                self.assertIsNone(summary.build_goal_visual(value))
        for accepted in (False, None, "true", 1):
            with self.subTest(accepted=accepted):
                value = frame()
                value.terminal["receipt"]["accepted"] = accepted
                self.assertIsNone(summary.build_goal_visual(value))

    def test_latest_matching_actual_input_precedes_archive_and_unseen_tool_output(self):
        value = frame()
        older = value.image_requests[0]
        wrong_session = {"model_request": 4, "images": [{"image_id": "wrong-map", "image": png(),
                                                         "metadata": metadata("other-map")}]}
        latest = {"model_request": 3, "images": [{"image_id": "latest-map", "image": png(),
                                                  "metadata": metadata(snapshot="latest-used")}]}
        value.image_requests = [older, latest, wrong_session]
        value.batch_calls = [SimpleNamespace(images=[SimpleNamespace(image=png(),
                                   metadata=metadata(snapshot="new-but-not-used"))])]
        store = SimpleNamespace(
            list_records=Mock(side_effect=AssertionError("archive must not be scanned")),
            recent_image_records=Mock(side_effect=AssertionError("archive must not be read")))
        result = summary.build_goal_visual(value, store)
        self.assertEqual(result["details"]["image_id"], "latest-map")
        self.assertEqual(result["details"]["source_snapshot_id"], "latest-used")
        self.assertEqual(result["details"]["basemap_kind"], "model_input")
        store.list_records.assert_not_called()
        store.recent_image_records.assert_not_called()

    def test_bounded_distinct_current_candidates_allow_corrupt_image_fallback(self):
        value = frame(False)
        def entry(image_id, payload, snapshot):
            return {"image_id": image_id, "image": payload, "metadata": metadata(snapshot=snapshot)}
        value.image_requests = [
            {"model_request": 1, "images": [entry("excluded-fourth", png(), "fourth")]},
            {"model_request": 2, "images": [entry("third", png(), "third")]},
            {"model_request": 3, "images": [entry("second", png(), "second")]},
            {"model_request": 4, "images": [entry("second", png(), "second")]},
            {"model_request": 5, "images": [entry("corrupt", b"broken png", "broken")]},
        ]
        store = SimpleNamespace(recent_image_records=Mock(side_effect=AssertionError("no archive read")))
        prepared = summary.prepare_goal_visual(value, store)
        self.assertEqual([item[2]["image_id"] for item in prepared["candidates"]],
                         ["corrupt", "second", "third"])
        store.recent_image_records.assert_not_called()
        result = summary.render_prepared_goal_visual(prepared)
        self.assertEqual(result["details"]["image_id"], "second")
        self.assertEqual(result["details"]["model_request"], 4)
        self.assertEqual(result["details"]["basemap_kind"], "model_input")

    def test_archive_lookup_uses_recent_bounded_query_and_never_full_scan(self):
        rows = [{"image_ids": ["newest"], "cycle": 3},
                {"image_ids": ["older"], "cycle": 2}]
        assets = {"newest": (metadata(snapshot="newest"), png()),
                  "older": (metadata(snapshot="older"), png())}
        store = SimpleNamespace(
            recent_image_records=Mock(return_value=rows),
            get_image=Mock(side_effect=assets.__getitem__),
            list_records=Mock(side_effect=AssertionError("unbounded archive scan")))
        result = summary.build_goal_visual(frame(False), store)
        store.recent_image_records.assert_called_once_with(source="observe_lidar", max_cycle=3, limit=8)
        store.list_records.assert_not_called()
        self.assertEqual(result["details"]["image_id"], "newest")
        self.assertEqual(result["details"]["original_cycle"], 3)

    def test_tool_return_fallback_explicitly_does_not_claim_model_input(self):
        value = frame(False)
        info = metadata()
        info["image_id"] = "tool-map"
        value.batch_calls = [SimpleNamespace(images=[SimpleNamespace(image=png(), metadata=info)])]
        result = summary.build_goal_visual(value)
        self.assertEqual(result["details"]["basemap_kind"], "tool_result")
        self.assertEqual(result["details"]["image_id"], "tool-map")
        self.assertIn("是否实际入模", result["details"]["basemap_note"])

    def test_session_mismatch_never_draws_target_on_old_coordinate_map(self):
        value = frame()
        value.image_requests[0]["images"][0]["metadata"]["map_session_id"] = "previous-map"
        result = summary.build_goal_visual(value)
        self.assertEqual(result["details"]["basemap_kind"], "schematic")
        self.assertEqual(result["details"]["map_session_id"], "map-one")
        self.assertIn("没有可用雷达底图", result["details"]["basemap_note"])
        self.assertNotEqual(result["details"].get("image_id"), "img-used-map")

    def test_missing_receipt_session_uses_unambiguous_schematic_not_unknown_map(self):
        for session in (None, ""):
            with self.subTest(session=session):
                value = frame()
                value.terminal["receipt"]["map_session_id"] = session
                value.image_requests[0]["images"][0]["metadata"]["map_session_id"] = session
                value.terminal["navigation_events"] = [{"kind": "navigation_status", "content": {
                    "map_session_id": session, "pose": {"x": -1., "y": 0.}}}]
                result = summary.build_goal_visual(value)
                self.assertNotIn("error", result)
                self.assertEqual(result["details"]["map_session_id"], session)
                self.assertEqual(result["details"]["basemap_kind"], "schematic")
                self.assertFalse(result["details"]["intent_line_drawn"])
                self.assertIn("不包含障碍信息", result["details"]["basemap_note"])
                self.assertNotIn("image_id", result["details"])

    def test_real_archive_fallback_ignores_future_cycles_and_wrong_map_sessions(self):
        value = frame(False)
        with tempfile.TemporaryDirectory() as directory:
            store = MemoryStore(Path(directory), "task_goal_summary_archive")
            try:
                archive_map(store, 1, snapshot="old-matching")
                expected_id = archive_map(store, 2, snapshot="latest-matching")
                archive_map(store, 3, session="different-map", snapshot="wrong-session")
                archive_map(store, 9, snapshot="future-cycle")
                result = summary.build_goal_visual(value, store)
                self.assertEqual(result["details"]["basemap_kind"], "archive")
                self.assertEqual(result["details"]["image_id"], expected_id)
                self.assertEqual(result["details"]["source_snapshot_id"], "latest-matching")
                self.assertEqual(result["details"]["original_cycle"], 2)
                self.assertIn("不表示本轮模型读取过它", result["details"]["basemap_note"])
            finally:
                store.close()

    def test_preparation_freezes_metadata_arguments_and_timings_without_raster_work(self):
        value = frame()
        value.calls = [SimpleNamespace(name="model", kind="model", model_request=2, seconds=4.5, ended_s=7.),
                       SimpleNamespace(name="set_lidar_goal", kind="tool", model_request=2,
                                       seconds=.2, started_s=7.3)]
        with patch("agent_harness.lidar_goal_trace.render_goal_overlay", side_effect=AssertionError("must defer raster")), \
                patch("PIL.Image.open", side_effect=AssertionError("must defer image decoding")):
            prepared = summary.prepare_goal_visual(value)
        value.terminal["arguments"]["x"] = 999.
        value.terminal["receipt"]["goal_id"] = "later-goal"
        value.image_requests[0]["images"][0]["metadata"]["views"]["overview"]["xmin"] = -999.
        value.calls[-1].seconds = 99.
        value.raw_record_ids.append("later-record")
        result = summary.render_prepared_goal_visual(prepared)
        self.assertEqual(result["details"]["goal_id"], "goal-new")
        self.assertEqual(result["details"]["requested"], {"x": 2., "y": 1.})
        self.assertEqual(result["details"]["bounds"]["xmin"], -8.6)
        self.assertEqual(result["details"]["goal_submission_s"], .2)
        self.assertEqual(result["details"]["raw_record_ids"], ["rec-original-one", "rec-original-two"])

    def test_archive_images_are_frozen_before_memory_is_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            store = MemoryStore(Path(directory), "task_goal_summary_closed")
            image_id = archive_map(store, 1)
            prepared = summary.prepare_goal_visual(frame(False), store)
            store.close()
            result = summary.render_prepared_goal_visual(prepared)
            self.assertEqual(result["details"]["basemap_kind"], "archive")
            self.assertEqual(result["details"]["image_id"], image_id)
            self.assertIsNotNone(result["image"])

    def test_model_and_submit_timing_match_request_and_preserve_observation_time(self):
        value = frame()
        value.calls = [SimpleNamespace(name="model1", kind="model", model_request=1, seconds=20., ended_s=4.),
                       SimpleNamespace(name="model3", kind="model", model_request=3, seconds=8.5, ended_s=10.),
                       SimpleNamespace(name="set_lidar_goal", kind="tool", model_request=3, seconds=.15, started_s=10.2),
                       SimpleNamespace(name="unrelated", kind="model", model_request=4, seconds=100., ended_s=500.)]
        result = summary.build_goal_visual(value)
        detail = result["details"]
        self.assertEqual(detail["model_api_s"], 8.5)
        self.assertEqual(detail["goal_submission_s"], .15)
        self.assertAlmostEqual(detail["model_response_to_submit_s"], .2)
        self.assertEqual(detail["observation_stamp_ns"], 100000000000)
        self.assertEqual(detail["accepted_stamp_ns"], 104250000000)
        self.assertEqual(detail["observation_to_accept_s"], 4.25)

    def test_schematic_uses_only_matching_session_pose_and_remains_labelled(self):
        for session, has_direction in [("map-one", True), ("old-map", False)]:
            with self.subTest(session=session):
                value = frame(False)
                value.terminal["navigation_events"] = [{"kind": "navigation_status", "content": {
                    "map_session_id": session, "pose": {"x": -1., "y": 0.}}}]
                result = summary.build_goal_visual(value)
                self.assertEqual(result["details"]["basemap_kind"], "schematic")
                self.assertEqual(result["details"]["intent_line_drawn"], has_direction)
                self.assertIn("不包含障碍信息", result["details"]["basemap_note"])

    def test_invalid_goal_and_render_failure_do_not_generate_fake_success(self):
        value = frame()
        value.terminal["arguments"]["x"] = float("nan")
        result = summary.build_goal_visual(value)
        self.assertIsNone(result["image"])
        self.assertIn("目标坐标无效", result["error"])
        with patch.object(summary, "_schematic", side_effect=RuntimeError("offline raster error")):
            result = summary.build_goal_visual(frame(False))
        self.assertIsNone(result["image"])
        self.assertIn("offline raster error", result["error"])
        self.assertEqual(result["details"]["goal_id"], "goal-new")

    def test_enrichment_only_fills_missing_fields_and_freezes_nested_geometry(self):
        existing = {"display_label": "keep-title"}
        source = metadata()
        previous = copy.deepcopy(source)
        enriched = summary.enrich_image_metadata(existing, source)
        self.assertEqual(enriched["map_session_id"], "map-one")
        self.assertEqual(enriched["view"], "overview")
        self.assertEqual(enriched["display_label"], "keep-title")
        source["views"]["overview"]["xmin"] = 999.
        self.assertEqual(enriched["views"], previous["views"])
        self.assertEqual(existing, {"display_label": "keep-title"})

    def test_conflicting_capture_identity_uses_whole_archived_geometry(self):
        for key, wrong_value in (("map_session_id", "wrong-session"),
                                 ("snapshot_id", "wrong-snapshot"), ("view", "local")):
            with self.subTest(conflict=key):
                archived = metadata()
                existing = metadata()
                existing[key] = wrong_value
                existing["views"]["overview"]["xmin"] = -999.
                existing["pose"]["x"] = 999.
                existing["observation_stamp_ns"] = 999
                existing["display_label"] = "preserved-label"
                previous = copy.deepcopy(existing)
                enriched = summary.enrich_image_metadata(existing, archived)
                for capture_key in ("map_session_id", "snapshot_id", "view", "views", "pose",
                                    "frame_id", "observation_stamp_ns"):
                    self.assertEqual(enriched[capture_key], archived[capture_key])
                self.assertIn(key, str(enriched["capture_metadata_conflicts"]))
                self.assertEqual(enriched["display_label"], "preserved-label")
                self.assertEqual(existing, previous)
                archived["views"]["overview"]["xmin"] = 999.
                self.assertEqual(enriched["views"]["overview"]["xmin"], -8.6)


if __name__ == "__main__":
    unittest.main()
