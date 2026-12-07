import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from PIL import Image

from agent_harness.lightnav_preview import PreviewRounds, TrackerReceipts, motor_graph
from agent_harness.lightnav_round import marked_jpeg, RoundArchive


class RoundTest(TestCase):
    def setUp(self):
        s = io.BytesIO()
        Image.new("RGB", (128, 80), (20, 20, 20)).save(s, "JPEG")
        self.jpg = s.getvalue()
        self.points = {"frame_size":[128,80], "apos_px":[0,0], "apos_state":"point",
                       "opos_px":[87,35], "opos_state":"point", "apos_clamped":True}

    def test_distinct_colors_and_preserved_coordinates(self):
        out = Image.open(io.BytesIO(marked_jpeg(self.jpg, self.points)))
        self.assertEqual(out.size, (128,118))
        orange = out.getpixel((4, 3))
        green = out.getpixel((87, 25))
        self.assertGreater(orange[0], orange[2]+25)
        self.assertGreater(green[1], green[0]+20)

    def test_model_uses_complete_panorama_without_reencoding(self):
        from agent_harness.lightnav_ros import panorama_frame

        source = io.BytesIO()
        Image.new("RGB", (96, 48), "red").save(source, "JPEG")
        sec, ns = divmod(time.time_ns(), 1000000000)
        header = SimpleNamespace(frame_id="insta360_panorama_optical", stamp=SimpleNamespace(sec=sec, nanosec=ns))
        message = SimpleNamespace(header=header, format="jpeg", data=source.getvalue())
        self.assertEqual(panorama_frame(message)[1], source.getvalue())
        message.header.frame_id = "insta360_dual_fisheye"
        with self.assertRaises(ValueError):
            panorama_frame(message)
        message.header.frame_id = "insta360_panorama_optical"
        message.data = self.jpg
        with self.assertRaises(ValueError):
            panorama_frame(message)

    def test_receipts_correlate_session_generation_capture_and_keep_first_switch(self):
        receipts = TrackerReceipts()
        base = dict(session_id="session", request_id="request", preview=True, accepted=True,
                    reason="trajectory_accepted", sequence=1, generation=2, capture_stamp_ns=100,
                    command_vy_m_s=.65, measured_yaw_rad_s=-.34)
        receipts.observe(dict(base, preview=False))
        receipts.observe(dict(base, request_id="old-task"))
        receipts.observe(dict(base, sequence=2))
        self.assertEqual(receipts.wait("session","request",2,1,100,0)["reason"], "missing_controller_receipt")
        receipts.observe(dict(base, capture_stamp_ns=98, command_vy_m_s=-.1))
        receipts.observe(base)
        receipts.observe(dict(base, command_vy_m_s=.7))
        self.assertEqual(receipts.wait("session","request",2,1,100,0)["command_vy_m_s"], .65)
        self.assertEqual(receipts.wait("session","request",2,1,101,0)["reason"], "capture_receipt_mismatch")
        receipts.observe(dict(base, reason="trajectory_replaced", sequence=2, generation=3,
                              replaced_request_id="request", replaced_generation=2, capture_stamp_ns=200))
        prior = receipts.wait("session","request",3,2,200,0)["prior_control_tick"]
        self.assertEqual(prior["command_vy_m_s"], .7)
        self.assertEqual(prior["measured_yaw_rad_s"], -.34)
        receipts.observe(dict(base, accepted=False, reason="capture_pose_unavailable", sequence=3, generation=4))
        self.assertFalse(receipts.wait("session","request",4,3,300,0)["accepted"])

    def test_preview_counts_accepted_rounds_and_fences_final_inference_until_cancel(self):
        rounds = PreviewRounds(2)
        advanced = []
        def infer():
            for seq, outcome in enumerate(("discarded_localization", "published", "discarded_unbracketed_capture",
                                           "published", "published"), 1):
                rounds(dict(seq=seq, outcome=outcome, stop=seq == 1), self.jpg)
                advanced.append(seq)
        producer = threading.Thread(target=infer, daemon=True)
        producer.start()
        try:
            for seq, reason in enumerate(("discarded_localization", "trajectory_accepted", "discarded_unbracketed_capture",
                                          "localization_changed", "trajectory_accepted"), 1):
                record, _ = rounds.items.get(timeout=1)
                self.assertEqual(record["seq"], seq)
                accepted = reason == "trajectory_accepted"
                self.assertEqual(rounds.resolve(record, dict(accepted=accepted, reason=reason)), seq == 5)
            self.assertEqual(rounds.accepted, 2)
            self.assertTrue(producer.is_alive())
            self.assertNotIn(5, advanced)
        finally:
            rounds.close()
            producer.join(timeout=1)
        self.assertEqual(advanced, [1,2,3,4,5])

    def test_preview_only_confirms_model_stop_after_controller_acknowledges(self):
        rounds = PreviewRounds(None)
        record = dict(seq=3, outcome="model_stop", stop=True)
        with self.assertRaisesRegex(RuntimeError, "round 3 failed"):
            rounds.resolve(record, dict(accepted=False, reason="stop_unconfirmed"))
        self.assertTrue(rounds.resolve(record, dict(accepted=True, reason="model_stop")))
        self.assertEqual(rounds.accepted, 1)

    def test_live_recovery_extends_watchdog_and_supersedes_missing_receipts(self):
        receipts = TrackerReceipts()
        heartbeat = dict(preview=True, accepted=True, odom_history_start_ns=0, odom_history_end_ns=0,
                         localization_ready=False, localization_revision_ns=7)
        with patch("agent_harness.lightnav_preview.time.monotonic", return_value=100):
            receipts.observe(heartbeat)
        self.assertEqual(receipts.wait("s", "r", 1, 1, 10, 0, revision=6)["reason"], "localization_changed")
        self.assertEqual(receipts.next_deadline(100, "waiting_localization"), 130)
        self.assertEqual(receipts.next_deadline(130, "waiting_localization"), 130)  # No new heartbeat.
        with patch("agent_harness.lightnav_preview.time.monotonic", return_value=125):
            receipts.observe(heartbeat)
        self.assertEqual(receipts.next_deadline(130, "waiting_localization"), 155)
        receipts.observe(dict(heartbeat, localization_ready=True, odom_history_start_ns=11, odom_history_end_ns=20))
        receipts.observe(heartbeat)  # Delayed start of the same revision.
        self.assertTrue(receipts.ready)
        self.assertEqual(receipts.next_deadline(155, "waiting_frame"), 155)

    def test_preview_requires_an_isolated_graph_before_navigation(self):
        topics = {"preview":[("/isolated/trajectory", [])]}
        node = SimpleNamespace(get_name=lambda:"preview", count_publishers=lambda topic:1,
                               get_publisher_names_and_types_by_node=lambda name, namespace:topics[name])
        check = lambda: motor_graph(node, "tracker", "/isolated", KeyError)
        self.assertIsNone(check())  # ROS has not discovered the tracking node.
        topics["tracker"] = [("/rosout", [])]
        self.assertIsNone(check())  # Its status publisher is still missing.
        topics["tracker"].append(("/isolated/status", []))
        self.assertEqual(check()["preview_motor_publishers"], 0)

    def test_preview_rejects_motor_publisher_even_when_other_node_is_undiscovered(self):
        for unsafe in ("/g1/cmd_vel_ori", "/lightnav/trajectory", "/isolated/unexpected_motor_command"):
            topics = {"tracker":[(unsafe, [])]}
            node = SimpleNamespace(get_name=lambda:"preview",
                                   get_publisher_names_and_types_by_node=lambda name, namespace:topics[name])
            with self.subTest(unsafe=unsafe), self.assertRaisesRegex(RuntimeError, "unexpected publisher"):
                motor_graph(node, "tracker", "/isolated", KeyError)

    def test_absent_or_wrong_geometry_leaves_scene_unmarked(self):
        for p in (None, dict(self.points, frame_size=[64,32]),
                  {"frame_size":[128,80], "opos_state":"not_visible", "apos_state":"rot_left"}):
            out = Image.open(io.BytesIO(marked_jpeg(self.jpg, p)))
            self.assertLess(out.crop((0,0,128,72)).convert("L").getextrema()[1], 32)

    def test_task_round_preserves_exact_bytes_and_correlated_fields(self):
        with TemporaryDirectory() as root:
            journal = RoundArchive(root)
            for seq in (1,2):
                self.assertTrue(journal({"request_id":"test", "seq":seq, "task_started_at_ns":1700000000000000000,
                                 "waypoints":[[0,0,0]]*10, "pointing":self.points},self.jpg))
            self.assertTrue(journal.close(timeout=5))
            f, = Path(root).rglob("*.jsonl")
            rows=[json.loads(line) for line in f.read_text().splitlines()]
            for i,row in enumerate(rows):
                self.assertEqual(row["inference_sequence"],i+1)
                self.assertEqual(len(row["waypoints"]),10)
                original, marked = [f.parent / x for x in row["image_paths"]]
                self.assertEqual(original.read_bytes(),self.jpg)
                with Image.open(marked) as result:
                    self.assertEqual(result.size, (128,118))
