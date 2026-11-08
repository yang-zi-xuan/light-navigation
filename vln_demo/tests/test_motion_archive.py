"""Decision views, direct-move results, task overview and index on the radar map."""
import base64
import io
import json
import math
import tempfile
import threading
import time
import unittest
from pathlib import Path

from PIL import Image

from agent_harness.motion_archive import MotionArchive, render_move_view, snapshot_base
from agent_harness.motion_plan import plan_move, predict_path


def snapshot(session="map-1", x=1.0, y=2.0, yaw=0.0):
    """A 40 m x 40 m full map at 10 px/m with one wall, like the bridge's fused_full."""
    image = Image.new("RGB", (400, 400), (255, 255, 255))
    for v in range(190, 196):
        for u in range(100, 300):
            image.putpixel((u, v), (0, 0, 0))
    buffer = io.BytesIO()
    image.save(buffer, format="PNG")
    geometry = {"xmin": -20.0, "xmax": 19.9, "ymin": -20.0, "ymax": 19.9, "plot_rect": [0, 0, 399, 399],
                "pixels_per_metre": 10.0, "x_right": True, "y_up": True}
    encoded = base64.b64encode(buffer.getvalue()).decode()
    return {"ok": True, "map_session_id": session, "snapshot_id": "snap-" + session, "frame_id": "map",
            "pose": {"x": x, "y": y, "yaw": yaw}, "images": {"fused": encoded, "fused_full": encoded},
            "views": {"fused": geometry, "fused_full": geometry}}


def wait_for(condition, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(.02)
    return False


class MotionArchiveTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.samples = []
        self.lock = threading.Lock()

        def history(session, since, until):
            with self.lock:
                return [dict(s) for s in self.samples if s["session"] == session and since <= s["t"] <= until]

        self.archive = MotionArchive(root=self.temporary.name, history=history, result_delay_s=.05)

    def tearDown(self):
        self.archive.close()
        self.temporary.cleanup()

    def test_snapshot_base_prefers_the_full_resolution_map(self):
        png, geometry = snapshot_base(snapshot())
        self.assertEqual(Image.open(io.BytesIO(png)).size, (400, 400))
        self.assertEqual(geometry["pixels_per_metre"], 10.0)

    def test_move_view_zooms_in_and_marks_start_path_and_actual(self):
        plan, _ = plan_move([{"turn_deg": -30}, {"forward_m": 2.0}])
        start = {"x": 1.0, "y": 2.0, "yaw": 0.0}
        predicted = predict_path(start, plan["segments"])
        png, geometry = snapshot_base(snapshot())
        actual = {"samples": [{"x": 1.0, "y": 2.0, "yaw": 0.0}, {"x": 2.6, "y": 1.1, "yaw": -.5}],
                  "end": {"x": 2.6, "y": 1.1, "yaw": -.5}, "forward_m": 1.6, "left_m": -.9, "turn_deg": -28.6,
                  "end_error_m": .1, "yaw_error_deg": 1.4}
        image, details = render_move_view(png, geometry, start, plan, predicted, title_time="12:00:00",
                                          reason="对正楼梯", status="已受理", request_id="r1", actual=actual)
        picture = Image.open(io.BytesIO(image)).convert("RGB")
        self.assertLess(details["metres_per_pixel"], .02, "the decision view is zoomed in, not the 10 px/m source")
        colours = set(picture.getdata())
        for colour in ((239, 108, 0), (21, 101, 192), (142, 36, 170)):
            self.assertIn(colour, colours)

    def test_direct_move_writes_view_result_overview_and_index(self):
        snap = snapshot()
        plan, wire = plan_move([{"forward_m": 1.0}])
        submitted = time.time_ns()
        with self.lock:
            for i in range(12):
                self.samples.append({"t": submitted + i * 100000000, "session": "map-1",
                                     "x": 1.0 + i * .08, "y": 2.0, "yaw": 0.0, "mode": "direct"})
        payload = {"op": "manual_step", "request_id": "wire-1", "owner_id": "owner", "reason": "过门",
                   "segments": wire, "plan": plan, "archive_context": {"task_id": "task-a", "request_id": "move-1"}}
        receipt = {"ok": True, "accepted": True, "status": "executing"}
        description = self.archive.enqueue_move(payload, receipt, submitted_ns=submitted, map_session_id="map-1",
                                                snapshot_factory=lambda: snap)
        self.assertEqual(description["status"], "queued")
        self.assertTrue(wait_for(lambda: Path(description["result_path"]).exists()), self.archive.lookup("wire-1"))
        record = json.loads(Path(description["record_path"]).read_text(encoding="utf-8"))
        self.assertEqual(record["source"], "direct")
        self.assertAlmostEqual(record["predicted_end"]["x"], 2.0, places=3)
        self.assertTrue(wait_for(lambda: "result" in json.loads(Path(description["record_path"]).read_text())))
        record = json.loads(Path(description["record_path"]).read_text(encoding="utf-8"))
        self.assertAlmostEqual(record["result"]["actual_body_displacement"]["forward_m"], .88, places=2)
        self.assertAlmostEqual(record["result"]["end_error_m"], .12, places=2)
        task = Path(description["record_path"]).parent.parent
        self.assertTrue(wait_for(lambda: (task / "决策索引.md").exists() and "实际" in (task / "决策索引.md").read_text()))
        self.assertTrue((task / "轨迹总览.png").exists())
        index = (task / "决策索引.md").read_text(encoding="utf-8")
        self.assertIn("直控", index)
        self.assertIn("过门", index)
        self.assertEqual(self.archive.enqueue_move(payload, receipt, submitted_ns=submitted, map_session_id="map-1",
                                                   snapshot_factory=lambda: snap)["command_id"], "wire-1")

    def test_radar_decisions_share_the_task_index_and_overview(self):
        snap = snapshot()
        record = {"command_id": "goal-1", "task_id": "task-b", "request_id": "g1", "kind": "goal",
                  "submitted_ns": time.time_ns(), "map_session_id": "map-1",
                  "payload": {"reason": "走廊尽头"}, "receipt": {"accepted": True},
                  "target": {"x": 6.0, "y": 2.0, "has_yaw": True, "yaw": math.pi / 2},
                  "archive": {"image_path": str(Path(self.temporary.name) / "x" / "决策" / "a_target.png"),
                              "record_path": str(Path(self.temporary.name) / "x" / "决策" / "a.json")}}
        view = self.archive.note_radar(record, snap)
        self.assertEqual(view["status"], "saved")
        self.assertTrue(view["path"].endswith("a_view.png"))
        self.assertTrue(Path(view["path"]).exists())
        task = self.archive._directories.directory_for("task-b")
        self.assertTrue(wait_for(lambda: (task / "决策索引.md").exists()))
        index = (task / "决策索引.md").read_text(encoding="utf-8")
        self.assertIn("雷达", index)
        self.assertIn("前 5.00 左 0.00", index)

    def test_moves_without_a_lidar_map_are_drawn_in_the_robot_frame(self):
        plan, wire = plan_move([{"turn_deg": 20}, {"forward_m": 1.5}])
        payload = {"op": "manual_step", "request_id": "wire-2", "plan": plan, "segments": wire,
                   "reason": "雷达重启中", "archive_context": {"task_id": "task-c", "request_id": "m2"}}
        description = self.archive.enqueue_move(payload, {"accepted": True, "status": "executing"},
                                                submitted_ns=time.time_ns(), map_session_id="",
                                                snapshot_factory=lambda: {"ok": False, "error": "navigation_not_received"})
        self.assertTrue(wait_for(lambda: (self.archive.lookup("wire-2") or {}).get("status") == "saved"))
        record = json.loads(Path(description["record_path"]).read_text(encoding="utf-8"))
        self.assertEqual(record["frame"], "body")
        self.assertEqual(record["map_unavailable"], "navigation_not_received")
        self.assertTrue(Path(description["view_path"]).exists())
        self.assertFalse(Path(description["result_path"]).exists(), "no lidar trail, so no result picture")
        task = Path(description["record_path"]).parent.parent
        self.assertTrue(wait_for(lambda: (task / "决策索引.md").exists()))
        self.assertIn("雷达未运行", (task / "决策索引.md").read_text(encoding="utf-8"))

    def test_a_move_without_a_plan_or_map_records_the_error(self):
        payload = {"op": "manual_step", "request_id": "wire-3", "archive_context": {"task_id": "task-d"}}
        description = self.archive.enqueue_move(payload, {"accepted": False, "error": "manual_takeover"},
                                                submitted_ns=time.time_ns(), map_session_id="map-1",
                                                snapshot_factory=lambda: {"ok": False, "error": "no_map"})
        self.assertTrue(wait_for(lambda: (self.archive.lookup("wire-3") or {}).get("status") == "error"))
        record = json.loads(Path(description["record_path"]).read_text(encoding="utf-8"))
        self.assertEqual(record["archive"]["error"], "no_map")


if __name__ == "__main__":
    unittest.main()
