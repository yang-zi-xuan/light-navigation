"""Keep the navigation and spatial MCPs on the same named-waypoint contract."""
import json
import unittest
from unittest.mock import patch

from agent_harness.spatial_waypoint import _task_api, read_spatial_target, spatial_target_schema


class SpatialWaypointTests(unittest.TestCase):
    def test_freshness_and_selected_side_reach_the_spatial_query(self):
        api = _task_api()
        spec = dict(task="panel", expected_session="7", name="button",
                    contact_point=dict(link="L_index_intermediate", site="model_tip"),
                    max_step_m=.12, tolerance_m=.004, min_hand_sample_ns="12345678",
                    after_sample=dict(feedback_epoch="a", joint_tick=10))
        api.validate_value(spatial_target_schema(), spec)
        step = dict(status="unavailable", name="button", frame="body/pelvis", reason="new_hand_sample_required")
        reply = dict(status="ok", task="panel", session="7", revision="3", frame="body/pelvis", tracking_step=step)

        def call(tool, args, *, timeout_s):
            self.assertEqual(tool, "get_spatial_marks")
            api.validate_value(api.SCENE_SCHEMAS[tool], args)
            self.assertEqual(args["tracking_step"], dict(name="button", sonic_side="left", max_step_m=.12,
                             tolerance_m=.004, after_sample=spec["after_sample"], min_hand_sample_ns="12345678"))
            self.assertEqual(args["body_time_basis"], "live_arm_held_shape")
            self.assertEqual(args["contact_point"], spec["contact_point"])
            return {"content": [{"type": "text", "text": json.dumps(reply)}]}

        with patch.object(api, "call_task", side_effect=call):
            self.assertEqual(read_spatial_target(spec, "left"), dict(step, session="7", revision="3"))
            reply["session"] = "8"
            with self.assertRaisesRegex(ValueError, "spatial_query_context_mismatch"):
                read_spatial_target(spec, "left")
