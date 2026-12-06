import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase

from PIL import Image

from agent_harness.lightnav_preview import panorama_jpeg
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
        source = io.BytesIO()
        Image.new("RGB", (96, 48), "red").save(source, "JPEG")
        message = SimpleNamespace(header=SimpleNamespace(frame_id="insta360_panorama_optical"), data=source.getvalue())
        self.assertEqual(panorama_jpeg(message), source.getvalue())
        message.header.frame_id = "insta360_dual_fisheye"
        with self.assertRaises(ValueError):
            panorama_jpeg(message)
        message.header.frame_id = "insta360_panorama_optical"
        message.data = self.jpg
        with self.assertRaises(ValueError):
            panorama_jpeg(message)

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
