import base64
import io
import json
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from PIL import Image

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import validate
from agent_harness.config import Settings
from agent_harness.realtime_video import _sample
from agent_harness.ros_sensor_bridge import dispatch_request
from agent_harness.ros_subscribers import RosSensorNode


def jpeg(color, size=(64, 32)):
    output = io.BytesIO()
    Image.new("RGB", size, color).save(output, "JPEG")
    return output.getvalue()


class Insta360CameraTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        cfg = Settings()
        buffer = object.__new__(RosSensorNode)
        buffer._lock = threading.Lock()
        buffer.insta360_topics = {"insta360_image": cfg.insta360_image_topic,
                                  "insta360_video_frame": cfg.insta360_video_topic}
        buffer.insta360_freshness_ms = cfg.insta360_freshness_ms
        buffer._insta360_jpegs = dict.fromkeys(buffer.insta360_topics)
        buffer._sensors = dict.fromkeys(buffer.insta360_topics)
        self.node = buffer
        self.runtime = RobotRuntime(request=self.request, journal_enabled=False)

    def request(self, payload, timeout):
        return dispatch_request(json.dumps(payload), self.node, None, None, None)

    def receive(self, sensor, data, stamp=None, frame_id="insta360_panorama_optical"):
        stamp = time.time_ns() if stamp is None else stamp
        sec, nanosec = divmod(stamp, 1_000_000_000)
        header = SimpleNamespace(frame_id=frame_id, stamp=SimpleNamespace(sec=sec, nanosec=nanosec))
        self.node._insta360_cb(sensor, SimpleNamespace(header=header, format="jpeg", data=data))
        return stamp

    async def test_independent_sources_preserve_exact_jpeg_in_astra_and_doubao(self):
        self.assertEqual(validate("navigation_observe", {"sources": ["insta360", "insta360_video"]}), "observe")
        data = jpeg("red")
        stamp = self.receive("insta360_image", data)
        result, _ = await self.runtime.observe(["insta360", "insta360_video"])
        still, missing = result["observations"]
        self.assertTrue(still["ok"])
        self.assertFalse(missing["ok"])
        self.assertEqual(still["capture_stamp_ns"], stamp)
        self.assertIsNone(await _sample(self.runtime, "insta360_video"))
        video = jpeg("blue")
        self.receive("insta360_video_frame", video)
        metadata, images = await self.runtime.observe(["insta360", "insta360_video"])
        self.assertTrue(metadata["ok"])
        self.assertEqual([base64.b64decode(frame["data"]) for frame in images], [data, video])
        sample = await _sample(self.runtime, "insta360_video")
        self.assertEqual(base64.b64decode(sample["jpeg_base64"]), video)
        self.assertEqual(sample["source"], "insta360_video")
        self.assertEqual(sample["projection"], "equirectangular")
        self.assertEqual(sample["bearing_frame"], "camera")
        self.assertNotIn("view_pose", metadata["observations"][1])

    async def test_invalid_or_stale_video_never_reuses_previous_or_still(self):
        data = jpeg("blue")
        self.receive("insta360_image", data)
        self.receive("insta360_video_frame", data)
        self.receive("insta360_video_frame", b"broken")
        self.assertIsNone(await _sample(self.runtime, "insta360_video"))
        self.receive("insta360_video_frame", data, frame_id="insta360_dual_fisheye")
        self.assertIsNone(await _sample(self.runtime, "insta360_video"))
        self.receive("insta360_video_frame", data, time.time_ns() - 10_000_000_000)
        reply, frames = await self.runtime.observation("insta360_video")
        self.assertFalse(reply["fresh"])
        self.assertEqual(frames, [])
        self.assertIsNotNone(await _sample(self.runtime, "insta360"))

    async def test_only_continuous_stitched_frames_reach_navigation_with_original_stamp(self):
        sink = self.node.lightnav_frame = Mock()
        data = jpeg("blue")
        self.receive("insta360_image", data)
        self.receive("insta360_video_frame", data, frame_id="dual_fisheye")
        self.receive("insta360_video_frame", jpeg("blue", (32, 32)))
        self.receive("insta360_video_frame", data, stamp=0)
        sink.assert_not_called()
        stamp = self.receive("insta360_video_frame", data)
        source, received, actual, capture, timing = sink.call_args.args
        self.assertEqual((source, actual, capture), ("insta360", data, stamp))
        self.assertGreater(received, 0)
        self.assertEqual(timing["stamp_basis"], "g1_sdk_ingress")
        self.assertEqual(timing["header_stamp_ns"], stamp)
        self.assertEqual(timing["center_bearing_body_rad"], 0.0)
