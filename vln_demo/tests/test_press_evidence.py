"""Exercise press verification with actual JPEGs, simulated receipts and a dedicated switch."""
import base64
import io
import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.model_projection import compact_codex_result
from agent_harness.panel_response import panel_displacement, read_panel_switch
from test_codex_runtime import Backend


TRACK = {"mark_px": [128, 128], "references_px": [[65, 65], [190, 68], [194, 181], [68, 194]]}


def jpeg(gray):
    stream = io.BytesIO()
    Image.fromarray(gray).save(stream, format="JPEG", quality=96)
    return {"jpeg_base64": base64.b64encode(stream.getvalue()).decode("ascii"),
            "jpeg_width": gray.shape[1], "jpeg_height": gray.shape[0]}


def switch(pressed, code=6):
    return {"available": True, "pressed": pressed, "device": "/dev/input/testpanel", "key_code": code}


class PanelImages(Backend):
    def __init__(self):
        super().__init__()
        rng = np.random.default_rng(7)
        baseline = rng.integers(0, 256, size=(256, 256), dtype=np.uint8)
        pressed = baseline.copy()
        pressed[115:142, 115:142] = rng.integers(0, 256, size=(27, 27), dtype=np.uint8)
        pressed[119:138, 128:147] = baseline[119:138, 119:138]
        self.baseline = jpeg(baseline)
        self.pressed = jpeg(np.roll(pressed, [3, 2], axis=(0, 1)))
        self.withdrawn = jpeg(np.roll(baseline, [2, -1], axis=(0, 1)))
        self.frame = self.baseline

    def request(self, payload, timeout_ms=0):
        if payload in ("phone_image", "phone_image_hd"):
            self.calls.append(payload)
            return {"ok": True, "fresh": True, "stamp_ns": time.time_ns(), **self.frame}
        return super().request(payload, timeout_ms)


class PressTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.bridge = PanelImages()
        self.runtime = RobotRuntime(request=self.bridge.request, controller="official")
        self.addAsyncCleanup(self.runtime.close, cancel=False)

    async def image(self, data, label=None, source="phone", measured_timing=True):
        self.bridge.frame = data
        args = {"sources": [source]}
        if label is not None:
            args["press_target_label"] = label
        result, images = await self.runtime.call("robot_observe", args)
        self.assertTrue(result["ok"], result)
        self.assertEqual(len(images), 1)
        image_id = compact_codex_result("robot_observe", result)["observations"][0]["image_id"]
        # Exposure timing is provided by a measured camera profile on the robot.
        frame = self.runtime.point_frames[image_id]
        if measured_timing:
            frame.update(exposure_earliest_ns=frame["stamp_ns"] - 100, exposure_latest_ns=frame["stamp_ns"])
        return image_id

    async def verify(self, phase, image, **extra):
        args = {"phase": phase, "image_id": image, **extra}
        result, images = await self.runtime.call("robot_check_press", args)
        self.assertEqual(images, [])
        return compact_codex_result("robot_check_press", result)

    async def baseline(self, label=None, **extra):
        image = await self.image(self.bridge.baseline, label)
        result = await self.verify("before", image, target_label="5", key_radius_px=15,
                                   key_center_px=[125, 125], **extra)
        self.assertTrue(result["ok"], result)
        return result["attempt_id"]

    def move(self, rid="press", reached=(.35, .18, .21), side="left"):
        now = time.time_ns()
        self.runtime.records[rid] = {
            "backend": "arm", "owner": self.runtime.owner, "issued_at_ns": now, "finished_at_ns": now,
            "receipt": {"accepted": True, "side": side, "trajectory_completed": True, "reached": list(reached)}}

    async def press(self, attempt, image, tip=(126, 127)):
        return await self.verify("press", image, attempt_id=attempt, arm_request_id="press",
                                 key_center_px=[126, 126], key_radius_px=16, tip_px=list(tip))

    async def test_optical_response_needs_alignment_and_rebound(self):
        with patch.dict(os.environ, {"LONGAN_PANEL_SWITCH_CONFIG": ""}):
            attempt = await self.baseline(tracking=TRACK)
            self.move()
            pressing = await self.press(attempt, await self.image(self.bridge.pressed))
            self.assertEqual(pressing["evidence"], "aligned_in_image")
            self.assertIsNone(pressing["contact_confirmed"])
            np.testing.assert_allclose(pressing["panel_tracking"]["residual_px"], [9, 0], atol=.2)
            self.move("withdraw", reached=(.30, .18, .21))
            after = await self.verify("after", await self.image(self.bridge.withdrawn), attempt_id=attempt,
                                      arm_request_id="withdraw")
            self.assertEqual(after["evidence"], "aligned_with_reversible_panel_motion", after)
            self.assertTrue(after["reversible_panel_motion"])
            self.assertIsNone(after["switch_activated"])
            self.assertIsNone(after["contact_confirmed"])
            self.assertFalse(self.bridge.motions())

    async def test_sample_switch_during_observation_independent_of_model_latency(self):
        with patch("agent_harness.press_evidence.read_panel_switch",
                   side_effect=[switch(False), switch(True), switch(False)]) as reader:
            attempt = await self.baseline(label="5")
            self.move()
            result = await self.press(attempt, await self.image(self.bridge.pressed, "5"))
            self.assertEqual(result["evidence"], "target_switch_activated", result)
            self.assertTrue(result["contact_confirmed"])
            self.move("withdraw", reached=(.30, .18, .21))
            result = await self.verify("after", await self.image(self.bridge.withdrawn, "5"),
                                       attempt_id=attempt, arm_request_id="withdraw")
            self.assertTrue(result["switch_release_observed"])
            self.assertEqual(reader.call_count, 3)

    async def test_stuck_remapped_and_off_target_switches(self):
        for before, during, tip, activated in ((switch(True), switch(True), (126, 126), None),
                                              (switch(False), switch(True, 7), (126, 126), None),
                                              (switch(False), switch(True), (200, 160), True)):
            with self.subTest(before=before, during=during, tip=tip), patch(
                    "agent_harness.press_evidence.read_panel_switch", side_effect=[before, during]):
                attempt = await self.baseline(label="5")
                self.move()
                result = await self.press(attempt, await self.image(self.bridge.pressed, "5"), tip)
                self.assertIsNone(result["contact_confirmed"])
                self.assertEqual(result["switch_activated"], activated)

    async def test_mismatched_frame_order_side_and_stationary_withdrawal(self):
        attempt = await self.baseline()
        image = await self.image(self.bridge.baseline)
        self.move()
        self.assertIn("after_completion", (await self.press(attempt, image))["error"])
        other = await self.image(self.bridge.pressed, source="phone_hd")
        self.assertIn("same_camera", (await self.press(attempt, other))["error"])
        pressing = await self.press(attempt, await self.image(self.bridge.pressed))
        self.assertTrue(pressing["ok"])
        for side, error in (("right", "same_arm"), ("left", "displacement_unconfirmed")):
            self.move("withdraw", side=side)
            result = await self.verify("after", await self.image(self.bridge.withdrawn), attempt_id=attempt,
                                       arm_request_id="withdraw")
            self.assertIn(error, result["error"])

    async def test_late_sample_expired_frame_and_intervening_step(self):
        with patch("agent_harness.press_evidence.read_panel_switch", return_value=switch(False)):
            image = await self.image(self.bridge.baseline)
            self.runtime.point_frames[image]["stamp_ns"] -= 5_000_000_000
            result = await self.verify("before", image, target_label="5", key_center_px=[120, 120], key_radius_px=15)
            self.assertIn("not_synchronized", result["switch"]["reason"])
            self.runtime.point_frames[image]["stamp_ns"] -= 30_000_000_000
            self.assertIn("fresh", (await self.verify("before", image, target_label="5",
                                key_center_px=[120, 120], key_radius_px=15))["error"])
            self.move()
            self.runtime.records["step"] = {"backend": "arm_step", "owner": self.runtime.arm_owner(),
                                            "issued_at_ns": time.time_ns()}
            image = await self.image(self.bridge.pressed)
            self.assertEqual((await self.press(result["attempt_id"], image))["error"], "arm_moved_since_evidence")

    async def test_switch_only_evidence_with_unmeasured_video_delay(self):
        with patch("agent_harness.press_evidence.read_panel_switch", side_effect=[switch(False), switch(True)]):
            attempt = await self.baseline(label="5")
            self.move()
            image = await self.image(self.bridge.pressed, "5", measured_timing=False)
            result = await self.press(attempt, image)
            self.assertTrue(result["switch_activated"])
            self.assertTrue(result["aligned_in_image"])
            self.assertFalse(result["image_timing_verified"])
            self.assertIsNone(result["contact_confirmed"])
            frame = self.runtime.point_frames[image]
            frame.update(exposure_earliest_ns=self.runtime.records["press"]["issued_at_ns"] - 100_000,
                         exposure_latest_ns=frame["stamp_ns"])
            result = await self.press(attempt, image)
            self.assertIn("exposure_may_precede", result["error"])

    async def test_required_fields_and_button_radius(self):
        image = await self.image(self.bridge.baseline)
        result = await self.verify("press", image, attempt_id="x", arm_request_id="q")
        self.assertFalse(result["ok"])
        result = await self.verify("before", image, target_label="5", key_center_px=[15, 15], key_radius_px=400)
        self.assertIn("visible_button", result["error"])
        self.assertFalse(self.runtime.press_attempts)

    def test_whole_scene_motion_and_blank_mark_have_no_deformation_evidence(self):
        track = panel_displacement(self.bridge.baseline, self.bridge.withdrawn, TRACK)
        np.testing.assert_allclose(track["residual_px"], [0, 0], atol=.1)
        blank = jpeg(np.full((256, 256), 128, dtype=np.uint8))
        with self.assertRaisesRegex(ValueError, "low_contrast"):
            panel_displacement(blank, blank, TRACK)
        with self.assertRaisesRegex(ValueError, "occluded"):
            panel_displacement(self.bridge.baseline, blank, TRACK)


class SwitchTests(unittest.TestCase):
    def test_dedicated_key_capability_and_level_are_read_independently(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "config.json"
            config.write_text(json.dumps({"5": {"device": "/dev/input/test-key", "key_code": 6}}))
            real_open = open

            def open_fake(name, *args, **kwargs):
                if str(name) == "/dev/input/test-key":
                    self.assertEqual(args, ("rb",))
                    return io.BytesIO(b"")
                return real_open(name, *args, **kwargs)

            with patch.dict(os.environ, {"LONGAN_PANEL_SWITCH_CONFIG": str(config)}), patch(
                    "agent_harness.panel_response.open", open_fake):
                self.assertEqual(read_panel_switch("4")["reason"], "no_switch_for_target")
                with patch("fcntl.ioctl") as ioctl:
                    self.assertEqual(read_panel_switch("5")["reason"], "key_code_unsupported")
                    self.assertEqual(ioctl.call_count, 1)

                def supported(device, command, buf, mutate):
                    self.assertTrue(mutate)
                    buf[-1] = 64 if command & 255 == 0x21 else 0

                with patch("fcntl.ioctl", side_effect=supported):
                    result = read_panel_switch("5")
                    self.assertTrue(result["available"])
                    self.assertFalse(result["pressed"])
                config.write_text("[]")
                self.assertEqual(read_panel_switch("5")["reason"], "switch_unavailable")
