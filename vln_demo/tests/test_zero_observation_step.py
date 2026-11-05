import math
import unittest

from agent_harness.vln_stick import ESTOP_MASK, accept_step


class ZeroObservationStepTests(unittest.TestCase):
    def accept(self, axes=(0.0, 0.0, 0.0), *, duration=1.0, joystick=None,
               phone=None, cloud=None, **kwargs):
        return accept_step(*axes, duration, joystick, phone, cloud, **kwargs)

    def test_exact_zero_accepts_without_camera_or_livox(self):
        result = self.accept()
        self.assertTrue(result["ok"])
        self.assertTrue(result["accepted"])
        self.assertEqual(tuple(result[key] for key in ("lx", "ly", "rx")),
                         (0.0, 0.0, 0.0))

    def test_exact_zero_accepts_stale_and_failed_camera_and_livox(self):
        result = self.accept(phone={"age_ms": 30000},
                             color={"error": "camera unavailable"},
                             cloud={"error": "no lidar"})
        self.assertTrue(result["ok"])

    def test_duration_bounds_still_apply_to_zero(self):
        for requested, expected in ((0.0, 1.0), (1.0, 1.0), (20.0, 20.0), (60.0, 60.0), (90.0, 60.0)):
            with self.subTest(requested=requested):
                result = self.accept(duration=requested)
                self.assertTrue(result["ok"])
                self.assertEqual(result["duration_s"], expected)

    def test_any_nonzero_axis_still_needs_fresh_camera(self):
        for axis in range(3):
            for value in (1e-12, -1e-12, 0.1, -0.1, 1.0):
                axes = [0.0, 0.0, 0.0]
                axes[axis] = value
                with self.subTest(axis=axis, value=value):
                    result = self.accept(tuple(axes))
                    self.assertFalse(result["ok"])
                    self.assertEqual(result["error"], "phone_stale")

    def test_any_nonzero_axis_still_needs_livox(self):
        result = self.accept((0.0, 0.0, 1e-12), phone={"age_ms": 10})
        self.assertFalse(result["ok"])
        self.assertEqual(result["error"], "livox_stale")

    def test_nonzero_command_retains_axis_and_duration_clamping(self):
        result = self.accept((2.0, -2.0, 0.3), duration=90,
                             phone={"age_ms": 10}, cloud={"age_ms": 10})
        self.assertTrue(result["ok"])
        self.assertEqual(tuple(result[key] for key in ("lx", "ly", "rx", "duration_s")),
                         (1.0, -1.0, 0.3, 60.0))

    def test_nonfinite_axis_never_gets_observation_exemption(self):
        for axis in range(3):
            for value in (math.nan, math.inf, -math.inf):
                axes = [0.0, 0.0, 0.0]
                axes[axis] = value
                with self.subTest(axis=axis, value=value):
                    result = self.accept(tuple(axes))
                    self.assertFalse(result["ok"])
                    self.assertEqual(result["error"], "phone_stale")
                    result = self.accept(tuple(axes), phone={"age_ms": 10},
                                         cloud={"age_ms": 10})
                    self.assertFalse(result["ok"])
                    self.assertEqual(result["error"], "non-finite stick command")

    def test_nonfinite_duration_never_gets_observation_exemption(self):
        for duration in (math.nan, math.inf, -math.inf):
            with self.subTest(duration=duration):
                result = self.accept(duration=duration)
                self.assertFalse(result["ok"])
                self.assertEqual(result["error"], "phone_stale")
                result = self.accept(duration=duration, phone={"age_ms": 10},
                                     cloud={"age_ms": 10})
                self.assertFalse(result["ok"])
                self.assertEqual(result["error"], "non-finite stick command")

    def test_exact_zero_keeps_remote_override_buttons_and_estop(self):
        for joystick, expected in (
            ({"axes": {"ly": 0.4}, "buttons_mask": 0}, "remote_override"),
            ({"buttons_mask": 1}, "remote_buttons"),
            ({"buttons_mask": ESTOP_MASK}, "estop"),
        ):
            with self.subTest(expected=expected):
                result = self.accept(joystick=joystick)
                self.assertFalse(result["ok"])
                self.assertEqual(result["error"], expected)

    def test_remote_refusal_stays_before_validation_and_sensor_checks(self):
        result = self.accept((math.nan, 0.0, 0.0),
                             joystick={"buttons_mask": ESTOP_MASK})
        self.assertFalse(result["ok"])
        self.assertEqual(result["error"], "estop")


if __name__ == "__main__":
    unittest.main()
