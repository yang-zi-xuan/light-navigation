"""Check the model-facing presentation of current LightNav tool results."""

import os
import unittest
from unittest.mock import patch

from agent_harness.model_projection import compact_codex_result


class NativeModelProjectionTests(unittest.TestCase):
    def phone_observation(self):
        return {
            "ok": True,
            "observations": [{
                "ok": True,
                "source": "phone",
                "capture_stamp_ns": 1200,
                "stamp_ns": 12345,
                "location": {"longitude": 116.1, "latitude": 39.1, "accuracy_m": 35.0},
            }],
            "robot": {"ok": True, "state": "ready", "execution_mode": "lidar_closed_loop"},
        }

    def test_phone_observation_preserves_geolocation_when_enabled(self):
        original = self.phone_observation()
        with patch.dict(os.environ, {"LONGAN_MODEL_GEOLOCATION": "1"}):
            self.assertEqual(compact_codex_result("navigation_observe", original), original)

    def test_phone_observation_gps_opt_out_preserves_capture_and_status(self):
        original = self.phone_observation()
        with patch.dict(os.environ, {"LONGAN_MODEL_GEOLOCATION": "0"}):
            projected = compact_codex_result("navigation_observe", original)

        self.assertNotIn("location", projected["observations"][0])
        self.assertIn("location", original["observations"][0])
        self.assertEqual(projected["observations"][0]["capture_stamp_ns"], 1200)
        self.assertEqual(projected["robot"], original["robot"])

    def test_status_keeps_the_current_shape(self):
        original = {"ok": True, "state": "ready", "camera_source": "phone", "execution_mode": "lidar_closed_loop"}
        projected = compact_codex_result("navigation_status", original)
        self.assertEqual(projected, original)
        self.assertIsNot(projected, original)


if __name__ == "__main__":
    unittest.main()
