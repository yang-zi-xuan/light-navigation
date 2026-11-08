"""Camera-only observation sequencing, using a fake clock and bridge; no hardware."""
import asyncio
import copy
import unittest

from agent_harness.pocket3_observation import Pocket3Observer, TOTAL_TIMEOUT_S


class Clock:
    def __init__(self):
        self.seconds = 100.0

    def monotonic(self):
        return self.seconds

    def monotonic_ns(self):
        return int(self.seconds * 1_000_000_000)

    def time_ns(self):
        return 1_700_000_000_000_000_000 + self.monotonic_ns()

    async def sleep(self, seconds):
        self.seconds += seconds
        await asyncio.sleep(0)


class Bridge:
    def __init__(self, clock):
        self.clock = clock
        self.position = {"pan_deg": 0.0, "tilt_deg": 0.0}
        self.requests = []
        self.controls = []
        self.ready = True
        self.writable = True
        self.control_outcome = "accepted"
        self.old_images = False
        self.old_low = False
        self.missing_hd = False
        self.old_state = False
        self.frozen_state_after_control = False
        self.no_readback = False
        self.move_after_image = False
        self.image_count = 0

    def state(self):
        stamp = self.clock.time_ns() - (10_000_000_000 if self.old_state else 0)
        if self.frozen_state_after_control and self.controls:
            stamp = 1_700_000_100_000_000_000
        return {"ok": self.ready, "fresh": self.ready, "connected": self.ready,
                "stamp_ns": stamp, "receive_time_ns": self.clock.monotonic_ns(),
                "angle_reference": "device_uncalibrated", "timestamp_source": "host_receive",
                "roll_deg": 0.4, "zoom_ratio": 1.5,
                "controls": {**{axis: {"value": 0.0 if self.no_readback else self.position[axis],
                                      "minimum": -180.0, "maximum": 180.0,
                                      "step": 1.0, "writable": self.writable}
                                 for axis in self.position}, "zoom_raw": {"value": 150}}}

    async def __call__(self, payload, timeout_ms=1000):
        self.requests.append((copy.deepcopy(payload), timeout_ms))
        self.clock.seconds += 0.02
        await asyncio.sleep(0)
        if payload == "pocket3_state":
            return self.state()
        if isinstance(payload, dict):
            self.controls.append(copy.deepcopy(payload))
            if self.control_outcome == "timeout":
                raise asyncio.TimeoutError("transport timeout")
            if self.control_outcome != "accepted":
                return {"ok": False, "success": False, "outcome": self.control_outcome,
                        "may_have_applied": True, "error": "state must be read before retry"}
            value = round(payload["value"])
            self.position[payload["control"]] = value
            return {"ok": True, "success": True, "outcome": "accepted", "control": payload["control"],
                    "requested_value": payload["value"], "applied_value": value,
                    "physical_arrival_confirmed": False}
        assert payload in {"pocket3_image", "pocket3_image_hd"}, payload
        self.image_count += 1
        if payload.endswith("hd") and self.missing_hd:
            return {"ok": False, "fresh": False, "error": "No Pocket 3 frame received"}
        old = self.old_images or (payload == "pocket3_image" and self.old_low)
        stamp = self.clock.time_ns() - (10_000_000_000 if old else 0)
        frame = {"ok": True, "fresh": True, "stamp_ns": stamp,
                 "receive_time_ns": self.clock.monotonic_ns(), "freshness_limit_ms": 2500,
                 "jpeg_base64": "aW1hZ2U=", "width": 1280 if payload.endswith("hd") else 640,
                 "height": 720 if payload.endswith("hd") else 360,
                 "test_position": dict(self.position), "mime_type": "image/jpeg"}
        if self.move_after_image:
            self.position["pan_deg"] += 10
        return frame


class OffsetBridge(Bridge):
    """Accept quantized commands but expose independent actual device readback."""
    def __init__(self, clock, **offsets):
        super().__init__(clock)
        self.offsets = offsets

    async def __call__(self, payload, timeout_ms=1000):
        result = await super().__call__(payload, timeout_ms=timeout_ms)
        if isinstance(payload, dict) and result.get("ok"):
            axis = payload["control"]
            self.position[axis] += self.offsets.get(axis, 0)
        return result


class Pocket3ObservationTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.clock = Clock()
        self.bridge = Bridge(self.clock)
        self.observer = Pocket3Observer(clock=self.clock, sleep=self.clock.sleep)

    async def observe(self, **changes):
        arguments = {"pan_deg": 30.0, "tilt_deg": -15.0, "resolution": "low", **changes}
        # The arrival tests below use a tight 5 deg tolerance; the default is checked separately.
        return await self.observer.observe(arguments, self.bridge, angle_tolerance_deg=5.0)

    async def test_default_tolerance_accepts_a_gimbal_settling_a_few_degrees_off(self):
        from agent_harness.pocket3_observation import DEFAULT_ANGLE_TOLERANCE_DEG
        self.assertEqual(DEFAULT_ANGLE_TOLERANCE_DEG, 10.0)
        self.assertLessEqual(TOTAL_TIMEOUT_S, 6.0)

    async def test_invalid_arguments_never_call_bridge(self):
        for arguments in [{}, {"pan_deg": 1, "tilt_deg": 0},
                          {"pan_deg": True, "tilt_deg": 0, "resolution": "low"},
                          {"pan_deg": "30", "tilt_deg": 0, "resolution": "low"},
                          {"pan_deg": float("nan"), "tilt_deg": 0, "resolution": "low"},
                          {"pan_deg": 0, "tilt_deg": float("inf"), "resolution": "low"},
                          {"pan_deg": 0, "tilt_deg": 0, "resolution": "invalid"},
                          {"pan_deg": 0, "tilt_deg": 0, "resolution": "low", "zoom_ratio": 2}]:
            with self.subTest(arguments=arguments):
                metadata, images = await self.observer.observe(arguments, self.bridge)
                self.assertFalse(metadata["ok"])
                self.assertTrue(metadata["error"])
                self.assertFalse(images)
        self.assertFalse(self.bridge.requests)

    async def test_all_ranges_and_writability_are_checked_before_first_write(self):
        for tilt, writable in [(200, True), (10, False)]:
            with self.subTest(tilt=tilt, writable=writable):
                self.bridge.writable = writable
                metadata, images = await self.observe(tilt_deg=tilt)
                self.assertFalse(metadata["ok"])
                self.assertFalse(images)
                self.assertFalse(self.bridge.controls)

    async def test_absolute_axes_quantization_readback_then_new_frame(self):
        metadata, images = await self.observe(pan_deg=30.2, tilt_deg=-15.2)
        self.assertTrue(metadata["ok"], metadata)
        self.assertEqual([(r["control"], r["value"]) for r in self.bridge.controls],
                         [("pan_deg", 30.2), ("tilt_deg", -15.2)])
        self.assertEqual(len({r["request_id"] for r in self.bridge.controls}), 2)
        self.assertEqual(metadata["applied_position"], {"pan_deg": 30, "tilt_deg": -15})
        self.assertEqual(set(metadata["axis_confirmations"]), {"pan_deg", "tilt_deg"})
        self.assertEqual(metadata["reported_position"]["zoom_ratio"], 1.5)
        self.assertEqual(metadata["reported_position"]["roll_deg"], 0.4)
        self.assertEqual(images["low"]["test_position"], {"pan_deg": 30, "tilt_deg": -15})
        self.assertGreater(images["low"]["stamp_ns"], metadata["state_confirmed_at_unix_ns"])
        self.assertGreater(images["low"]["receive_time_ns"], metadata["state_confirmed_monotonic_ns"])
        self.assertFalse(metadata["physical_arrival_confirmed"])
        self.assertEqual(metadata["confirmation"], "state_readback")
        self.assertNotIn("jpeg_base64", repr(metadata))
        self.assertFalse(self.observer.lock.locked())

    async def test_already_aimed_camera_is_not_written_but_still_requires_new_image(self):
        metadata, images = await self.observe(pan_deg=0, tilt_deg=0, resolution="hd")
        self.assertTrue(metadata["ok"], metadata)
        self.assertFalse(self.bridge.controls)
        self.assertEqual(set(images), {"hd"})
        self.assertEqual(metadata["applied_position"], {"pan_deg": 0, "tilt_deg": 0})
        self.assertGreater(images["hd"]["stamp_ns"], metadata["state_confirmed_at_unix_ns"])

    async def test_trace_sized_readback_offsets_confirm_both_axes_and_return_new_images(self):
        for pan, pan_offset, tilt_offset in [(-35, -1.2, 0.9), (-30, 0.7, 1.0)]:
            with self.subTest(pan=pan):
                self.setUp()
                self.bridge = OffsetBridge(self.clock, pan_deg=pan_offset, tilt_deg=tilt_offset)
                metadata, images = await self.observe(pan_deg=pan, tilt_deg=-10, resolution="both")
                self.assertTrue(metadata["ok"], metadata)
                self.assertEqual([r["control"] for r in self.bridge.controls], ["pan_deg", "tilt_deg"])
                self.assertEqual(set(metadata["axis_confirmations"]), {"pan_deg", "tilt_deg"})
                self.assertEqual(metadata["stage"], "complete")
                self.assertIsNone(metadata["waiting_axis"])
                self.assertEqual(metadata["pending_streams"], [])
                self.assertEqual(metadata["angle_tolerance_deg"], {"pan_deg": 5.0, "tilt_deg": 5.0})
                self.assertAlmostEqual(metadata["angle_error_deg"]["pan_deg"], abs(pan_offset))
                self.assertAlmostEqual(metadata["angle_error_deg"]["tilt_deg"], abs(tilt_offset))
                for image in images.values():
                    self.assertGreater(image["stamp_ns"], metadata["state_confirmed_at_unix_ns"])
                    self.assertEqual(image["test_position"], {"pan_deg": pan + pan_offset, "tilt_deg": -10 + tilt_offset})
                self.assertFalse(metadata["physical_arrival_confirmed"])

    async def test_each_axis_accepts_exactly_five_degrees_in_both_directions(self):
        for pan_offset, tilt_offset in [(5.0, -5.0), (-5.0, 5.0)]:
            with self.subTest(pan_offset=pan_offset, tilt_offset=tilt_offset):
                self.setUp()
                self.bridge = OffsetBridge(self.clock, pan_deg=pan_offset, tilt_deg=tilt_offset)
                metadata, images = await self.observe()
                self.assertTrue(metadata["ok"], metadata)
                self.assertEqual(set(images), {"low"})
                self.assertEqual(metadata["angle_error_deg"], {"pan_deg": 5.0, "tilt_deg": 5.0})
                self.assertEqual(metadata["requested_position"], {"pan_deg": 30.0, "tilt_deg": -15.0})
                self.assertEqual(metadata["reported_position"]["pan_deg"], 30 + pan_offset)
                self.assertEqual(metadata["reported_position"]["tilt_deg"], -15 + tilt_offset)

    async def test_over_five_degrees_times_out_on_the_actual_axis_before_reading_images(self):
        for axis, stage, sent in [("pan_deg", "confirm_pan", ["pan_deg"]),
                                 ("tilt_deg", "confirm_tilt", ["pan_deg", "tilt_deg"])]:
            for sign in (-1, 1):
                with self.subTest(axis=axis, sign=sign):
                    self.setUp()
                    self.bridge = OffsetBridge(self.clock, **{axis: sign * 5.01})
                    metadata, images = await self.observe()
                    self.assertFalse(metadata["ok"])
                    self.assertFalse(images)
                    self.assertEqual(self.bridge.image_count, 0)
                    self.assertEqual([r["control"] for r in self.bridge.controls], sent)
                    self.assertEqual(metadata["stage"], stage)
                    self.assertEqual(metadata["failure_stage"], stage)
                    self.assertEqual(metadata["waiting_axis"], axis)
                    self.assertEqual(metadata["error_code"], "observation_timeout")
                    self.assertIn(stage, metadata["error"])
                    self.assertAlmostEqual(metadata["angle_error_deg"][axis], 5.01)

    async def test_quantized_command_cannot_expand_the_window_beyond_the_requested_direction(self):
        self.bridge = OffsetBridge(self.clock, pan_deg=-4.9)
        metadata, images = await self.observe(pan_deg=30.49)
        self.assertFalse(metadata["ok"], metadata)
        self.assertFalse(images)
        self.assertEqual(self.bridge.image_count, 0)
        self.assertEqual(metadata["control_results"][0]["applied_value"], 30)
        self.assertAlmostEqual(metadata["reported_position"]["pan_deg"], 25.1)
        self.assertAlmostEqual(metadata["angle_error_deg"]["pan_deg"], 5.39)
        self.assertEqual(metadata["failure_stage"], "confirm_pan")

    async def test_small_three_degree_adjustments_are_still_sent_to_both_axes(self):
        metadata, images = await self.observe(pan_deg=3, tilt_deg=-3)
        self.assertTrue(metadata["ok"], metadata)
        self.assertEqual([(r["control"], r["value"]) for r in self.bridge.controls],
                         [("pan_deg", 3), ("tilt_deg", -3)])
        self.assertEqual(images["low"]["test_position"], {"pan_deg": 3, "tilt_deg": -3})

    async def test_unchanged_precommand_readback_inside_five_degrees_does_not_confirm_a_write(self):
        self.bridge.no_readback = True
        metadata, images = await self.observe(pan_deg=3, tilt_deg=-3)
        self.assertFalse(metadata["ok"], metadata)
        self.assertFalse(images)
        self.assertEqual(metadata["failure_stage"], "confirm_pan")
        self.assertEqual(metadata["waiting_axis"], "pan_deg")
        self.assertEqual(metadata["wait_reason"], "control_response")
        self.assertEqual([r["control"] for r in self.bridge.controls], ["pan_deg"])
        self.assertEqual(self.bridge.image_count, 0)
        self.assertNotIn("pan_deg", metadata["axis_confirmations"])
        self.assertAlmostEqual(metadata["angle_error_deg"]["pan_deg"], 3.0)

    async def test_readback_window_does_not_grow_with_command_step(self):
        class CoarseStepBridge(OffsetBridge):
            def state(self):
                state = super().state()
                for axis in ("pan_deg", "tilt_deg"):
                    state["controls"][axis]["step"] = 20.0
                return state

        self.bridge = CoarseStepBridge(self.clock, pan_deg=5.01)
        metadata, images = await self.observe(pan_deg=60, tilt_deg=-40)
        self.assertFalse(metadata["ok"], metadata)
        self.assertFalse(images)
        self.assertEqual(metadata["angle_tolerance_deg"]["pan_deg"], 5.0)
        self.assertEqual(metadata["failure_stage"], "confirm_pan")

    async def test_invalid_readback_tolerance_is_rejected_before_any_bridge_call(self):
        arguments = {"pan_deg": 30, "tilt_deg": -15, "resolution": "low"}
        for tolerance in (0, -1, float("nan"), float("inf"), True, False, "5", None):
            with self.subTest(tolerance=tolerance):
                metadata, images = await self.observer.observe(
                    arguments, self.bridge, angle_tolerance_deg=tolerance)
                self.assertFalse(metadata["ok"])
                self.assertTrue(metadata["error"])
                self.assertFalse(images)
                self.assertFalse(self.bridge.requests)

    async def test_configured_stricter_readback_window_is_used(self):
        self.bridge = OffsetBridge(self.clock, pan_deg=1.1)
        metadata, images = await self.observer.observe(
            {"pan_deg": 30, "tilt_deg": -15, "resolution": "low"}, self.bridge,
            angle_tolerance_deg=1.0)
        self.assertFalse(metadata["ok"], metadata)
        self.assertFalse(images)
        self.assertEqual(metadata["angle_tolerance_deg"], {"pan_deg": 1.0, "tilt_deg": 1.0})
        self.assertEqual(metadata["failure_stage"], "confirm_pan")

    async def test_both_streams_come_from_the_same_locked_direction(self):
        metadata, images = await self.observe(resolution="both")
        self.assertTrue(metadata["ok"], metadata)
        self.assertEqual(set(images), {"low", "hd"})
        for frame in images.values():
            self.assertEqual(frame["test_position"], {"pan_deg": 30, "tilt_deg": -15})
        self.assertEqual(set(metadata["images"]), {"low", "hd"})

    async def test_source_old_image_is_rejected_even_with_fresh_receive_and_ok_flags(self):
        self.bridge.old_images = True
        metadata, images = await self.observe()
        self.assertFalse(metadata["ok"])
        self.assertIn("timed out", metadata["error"])
        self.assertFalse(images)
        self.assertFalse(metadata["images"]["low"]["ok"])
        self.assertTrue(metadata["images"]["low"]["upstream_ok"])
        self.assertLessEqual(self.clock.monotonic() - 100, TOTAL_TIMEOUT_S + 0.05)
        self.assertEqual(metadata["stage"], "read_images")
        self.assertEqual(metadata["failure_stage"], "read_images")
        self.assertEqual(metadata["error_code"], "observation_timeout")
        self.assertIsNone(metadata["waiting_axis"])
        self.assertEqual(metadata["pending_streams"], ["low"])
        self.assertIn("read_images", metadata["error"])

    async def test_acceptance_without_new_target_readback_never_reads_images(self):
        for no_readback, old_state in [(True, False), (False, True)]:
            with self.subTest(no_readback=no_readback, old_state=old_state):
                self.setUp()
                self.bridge.no_readback, self.bridge.old_state = no_readback, old_state
                metadata, images = await self.observe()
                self.assertFalse(metadata["ok"])
                self.assertFalse(images)
                self.assertIsNone(metadata["state_confirmed_at_unix_ns"])
                self.assertEqual(self.bridge.image_count, 0)

    async def test_control_timeout_and_unknown_outcome_are_not_retried(self):
        for outcome in ["timeout", "unknown"]:
            with self.subTest(outcome=outcome):
                self.setUp()
                self.bridge.control_outcome = outcome
                metadata, images = await self.observe()
                self.assertFalse(metadata["ok"])
                self.assertFalse(images)
                self.assertEqual(len(self.bridge.controls), 1)
                self.assertEqual(self.bridge.image_count, 0)
                self.assertTrue(metadata["control_results"][0]["may_have_applied"])

    async def test_control_acceptance_with_cached_state_cannot_confirm_the_direction(self):
        self.bridge.frozen_state_after_control = True
        metadata, images = await self.observe()
        self.assertFalse(metadata["ok"])
        self.assertFalse(images)
        self.assertEqual(len(self.bridge.controls), 1)
        self.assertEqual(self.bridge.image_count, 0)
        self.assertIsNone(metadata["state_confirmed_at_unix_ns"])

    async def test_compound_pan_tilt_waits_for_each_axis_instead_of_overwriting_pending_motion(self):
        class CompoundBridge(Bridge):
            def __init__(self, clock):
                super().__init__(clock)
                self.pending = {}
                self.overwrites = 0
                self.command_times = {}
                self.ready_times = {}

            def state(self):
                for axis, (value, ready_at) in list(self.pending.items()):
                    if self.clock.monotonic() >= ready_at:
                        self.position[axis] = value
                        del self.pending[axis]
                return super().state()

            async def __call__(self, payload, timeout_ms=1000):
                if isinstance(payload, dict):
                    self.state()
                    axis = payload['control']
                    other = 'tilt_deg' if axis == 'pan_deg' else 'pan_deg'
                    # The USB composite write preserves the other axis's CURRENT
                    # value. An early second write therefore cancels its target.
                    if other in self.pending:
                        del self.pending[other]
                        self.overwrites += 1
                    current = self.position[axis]
                    reply = await super().__call__(payload, timeout_ms=timeout_ms)
                    target = self.position[axis]
                    self.position[axis] = current
                    self.command_times[axis] = self.clock.monotonic()
                    self.ready_times[axis] = self.clock.monotonic() + (0.8 if axis == 'pan_deg' else 0.3)
                    self.pending[axis] = (target, self.ready_times[axis])
                    return reply
                return await super().__call__(payload, timeout_ms=timeout_ms)

        self.bridge = CompoundBridge(self.clock)
        metadata, images = await self.observe(pan_deg=5, tilt_deg=22, resolution='both')
        self.assertTrue(metadata['ok'], metadata)
        self.assertEqual(self.bridge.overwrites, 0)
        self.assertEqual(len(self.bridge.controls), 2)
        self.assertGreaterEqual(self.bridge.command_times['tilt_deg'], self.bridge.ready_times['pan_deg'] + 0.5)
        self.assertEqual(set(metadata['axis_confirmations']), {'pan_deg', 'tilt_deg'})
        for frame in images.values():
            self.assertEqual(frame['test_position'], {'pan_deg': 5, 'tilt_deg': 22})

    async def test_no_available_state_never_sends_control(self):
        self.bridge.ready = False
        metadata, images = await self.observe()
        self.assertFalse(metadata["ok"])
        self.assertFalse(images)
        self.assertFalse(self.bridge.controls)

    async def test_persistent_direction_change_waits_without_reissuing_controls_or_returning_images(self):
        self.bridge.move_after_image = True
        metadata, images = await self.observe()
        self.assertFalse(metadata["ok"])
        self.assertIn("timed out", metadata["error"])
        self.assertFalse(images)
        self.assertEqual(len(self.bridge.controls), 2)
        self.assertGreaterEqual(metadata["settle_reset_count"], 1)
        self.assertIsNone(metadata["state_confirmed_at_unix_ns"])
        self.assertFalse(metadata["images"]["low"]["ok"])
        self.assertFalse(metadata["images"]["low"]["post_aim_frame"])
        self.assertLessEqual(self.clock.monotonic() - 100, TOTAL_TIMEOUT_S + 0.05)

    async def test_transient_direction_change_resettles_and_uses_later_images(self):
        class DriftingBridge(Bridge):
            def __init__(self, clock):
                super().__init__(clock)
                self.first_image_stamp = None
                self.recovery_state_reads = 0

            async def __call__(self, payload, timeout_ms=1000):
                if payload == 'pocket3_state' and self.first_image_stamp is not None:
                    self.recovery_state_reads += 1
                    if self.recovery_state_reads == 3:
                        self.position['pan_deg'] = 30
                frame = await super().__call__(payload, timeout_ms=timeout_ms)
                if payload == 'pocket3_image' and self.first_image_stamp is None:
                    self.first_image_stamp = frame['stamp_ns']
                    self.position['pan_deg'] = 40
                return frame

        self.bridge = DriftingBridge(self.clock)
        metadata, images = await self.observe(resolution='both')
        self.assertTrue(metadata['ok'], metadata)
        self.assertEqual(len(self.bridge.controls), 2)
        self.assertEqual(metadata['settle_reset_count'], 1)
        self.assertGreater(metadata['state_confirmed_at_unix_ns'], self.bridge.first_image_stamp)
        self.assertEqual(set(images), {'low', 'hd'})
        for frame in images.values():
            self.assertGreater(frame['stamp_ns'], metadata['state_confirmed_at_unix_ns'])
            self.assertEqual(frame['test_position'], {'pan_deg': 30, 'tilt_deg': -15})

    async def test_partial_both_stream_result_is_explicitly_unsuccessful(self):
        self.bridge.missing_hd = True
        metadata, images = await self.observe(resolution="both")
        self.assertFalse(metadata["ok"])
        self.assertEqual(set(images), {"low"})
        self.assertFalse(metadata["images"]["hd"]["ok"])
        self.assertTrue(metadata["error"])
        self.assertEqual(metadata["failure_stage"], "read_images")
        self.assertEqual(metadata["pending_streams"], ["hd"])

    async def test_concurrent_requests_never_mix_directions(self):
        first, second = await asyncio.gather(
            self.observe(pan_deg=30, tilt_deg=-15, resolution="both"),
            self.observe(pan_deg=-50, tilt_deg=20, resolution="both"))
        for (metadata, images), pan, tilt in [(first, 30, -15), (second, -50, 20)]:
            self.assertTrue(metadata["ok"], metadata)
            self.assertEqual(set(images), {"low", "hd"})
            self.assertTrue(all(frame["test_position"] == {"pan_deg": pan, "tilt_deg": tilt}
                                for frame in images.values()))
        self.assertEqual([r["control"] for r in self.bridge.controls],
                         ["pan_deg", "tilt_deg", "pan_deg", "tilt_deg"])


if __name__ == "__main__":
    unittest.main()
