"""Real local ZMQ packets exercise first-call depth and source-age handling."""
import asyncio
import json
import os
import time
import unittest
from unittest.mock import patch
import uuid

import numpy as np
import zmq

from agent_harness.codex_depth import format_depth
from agent_harness.codex_runtime import RobotRuntime


class CodexDepthTests(unittest.IsolatedAsyncioTestCase):
    async def capture(self, clock="unix_time", age_ms=0, raw=False):
        endpoint = "inproc://codex-depth-" + uuid.uuid4().hex
        publisher = zmq.Context.instance().socket(zmq.PUB)
        publisher.setsockopt(zmq.LINGER, 0)
        publisher.bind(endpoint)
        heartbeat = []
        runtime = RobotRuntime()

        async def publish():
            # The observation is already awaiting readiness when this runs.
            await asyncio.sleep(0.06)
            heartbeat.append(True)
            header = {"version": 1, "dtype": "uint16", "width": 2, "height": 2,
                      "frame_id": 1, "capture_time_ns": time.time_ns() - int(age_ms * 1e6),
                      "clock": clock, "depth_scale": 0.001}
            pixels = np.array([[1000, 0], [2000, 3000]], dtype=np.uint16).tobytes()
            for _ in range(10):
                if raw:
                    publisher.send(pixels)
                else:
                    publisher.send_multipart([json.dumps(header).encode(), pixels])
                await asyncio.sleep(0.02)

        with patch.dict(os.environ, {"D435_ZMQ_ADDR": endpoint,
                                     "D435_FRAME_WIDTH": "2", "D435_FRAME_HEIGHT": "2"}):
            task = asyncio.create_task(publish())
            try:
                result = await runtime.observation("depth")
                self.assertTrue(heartbeat, "first-frame wait must yield to other work")
                return result
            finally:
                await task
                await runtime.close(cancel=False)
                publisher.close(0)

    async def test_first_cli_lifetime_observation_gets_a_delayed_first_packet(self):
        metadata, images = await self.capture()
        self.assertTrue(metadata["ok"])
        self.assertTrue(metadata["fresh"])
        self.assertFalse(metadata["source_freshness_unknown"])
        self.assertEqual(metadata["source_clock"], "unix_time")
        self.assertEqual(metadata["source_timestamp_reference"], "capture")
        self.assertEqual(len(images), 1)

    async def test_recently_received_old_capture_is_rejected(self):
        metadata, images = await self.capture(age_ms=5000)
        self.assertFalse(metadata["ok"])
        self.assertFalse(metadata["source_fresh"])
        self.assertGreater(metadata["source_age_ms"], 4900)
        self.assertLess(metadata["age_ms"], 500)
        self.assertEqual(images, [])

    async def test_future_source_timestamp_is_rejected(self):
        metadata, images = await self.capture(age_ms=-5000)
        self.assertFalse(metadata["ok"])
        self.assertFalse(metadata["source_fresh"])
        self.assertEqual(images, [])

    async def test_host_time_is_labelled_as_upstream_host(self):
        metadata, images = await self.capture(clock="host_time")
        self.assertTrue(metadata["ok"])
        self.assertTrue(metadata["fresh"])
        self.assertEqual(metadata["source_timestamp_reference"], "upstream_host")
        self.assertEqual(len(images), 1)

    async def test_raw_legacy_packet_never_claims_verified_source_freshness(self):
        metadata, images = await self.capture(raw=True)
        self.assertTrue(metadata["ok"])
        self.assertIsNone(metadata["fresh"])
        self.assertIsNone(metadata["source_age_ms"])
        self.assertTrue(metadata["source_freshness_unknown"])
        self.assertEqual(metadata["freshness_basis"], "receive_only")
        self.assertIn("unverified", metadata["warning"])
        self.assertEqual(len(images), 1)

    async def test_unknown_clock_does_not_compare_unrelated_time_domains(self):
        metadata, images = await self.capture(clock="mujoco_sim_time", age_ms=5000)
        self.assertTrue(metadata["ok"])
        self.assertIsNone(metadata["fresh"])
        self.assertIsNone(metadata["source_age_ms"])
        self.assertTrue(metadata["source_freshness_unknown"])
        self.assertEqual(len(images), 1)

    async def test_no_publisher_has_a_bounded_initial_wait(self):
        with patch.dict(os.environ, {"D435_ZMQ_ADDR": "inproc://codex-no-depth-" + uuid.uuid4().hex}):
            runtime = RobotRuntime()
            started = time.monotonic()
            try:
                metadata, images = await runtime.observation("depth")
                elapsed = time.monotonic() - started
                self.assertLess(elapsed, 1.5)
                self.assertFalse(metadata["ok"])
                self.assertEqual(images, [])
                second = time.monotonic()
                await runtime.observation("depth")
                self.assertLess(time.monotonic() - second, 0.2)
            finally:
                await runtime.close(cancel=False)

    def test_receive_stale_frame_is_rejected_even_with_recent_capture(self):
        metadata, images = format_depth({"age_ms": 501, "source_fresh": True})
        self.assertFalse(metadata["ok"])
        self.assertEqual(images, [])


if __name__ == "__main__":
    unittest.main()
