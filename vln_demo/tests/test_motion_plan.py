"""robot_move amounts -> timed joystick segments, using one calibration table."""
import math
import unittest

from agent_harness.motion_plan import CALIBRATION, MovePlanError, plan_move, predict_path


def command(stick, maximum):
    """The locomotion controller's own post-deadband mapping."""
    deadband = CALIBRATION["deadband"]
    return 0.0 if abs(stick) <= deadband else math.copysign((abs(stick) - deadband) / (1 - deadband) * maximum, stick)


class MovePlanTests(unittest.TestCase):
    def test_sticks_reproduce_the_requested_speeds_through_the_controller_mapping(self):
        plan, wire = plan_move([{"forward_m": 1.0, "speed_m_s": .5}, {"left_m": -.4}, {"turn_deg": 50}])
        speeds = [segment["speed"] for segment in plan["segments"]]
        self.assertAlmostEqual(command(wire[0]["ly"], 1.0), .5, places=3)
        self.assertAlmostEqual(command(-wire[1]["lx"], .5), speeds[1]["left_m_s"], places=3)
        self.assertAlmostEqual(math.degrees(command(-wire[2]["rx"], 1.57)), speeds[2]["turn_deg_s"], places=1)
        self.assertGreater(wire[1]["lx"], 0, "moving right is a positive lx")
        self.assertLess(wire[2]["rx"], 0, "turning left is a negative rx")

    def test_each_segment_pays_the_startup_lag_once_and_continuing_axes_do_not(self):
        plan, wire = plan_move([{"forward_m": 1.2}, {"forward_m": 1.2, "turn_deg": 5}])
        lag = CALIBRATION["startup_lag_s"]
        self.assertAlmostEqual(wire[0]["duration_s"], 1.2 / 1.0 + lag["forward"], places=3)
        self.assertAlmostEqual(plan["segments"][1]["startup_lag_s"], lag["turn"], places=3,
                               msg="only the newly started turn pays a lag")
        alone, _ = plan_move([{"turn_deg": -15}])
        self.assertAlmostEqual(alone["segments"][0]["duration_s"], 15 / math.degrees(1.57) + lag["turn"], places=3)

    def test_unspecified_speeds_run_at_each_axis_limit(self):
        plan, wire = plan_move([{"forward_m": 2.0}, {"forward_m": -1.0}, {"left_m": 1.0}])
        speeds = [segment["speed"] for segment in plan["segments"]]
        self.assertEqual((speeds[0]["forward_m_s"], speeds[1]["forward_m_s"], speeds[2]["left_m_s"]), (1.0, -.6, .5))
        self.assertEqual((wire[0]["ly"], wire[1]["ly"], wire[2]["lx"]), (1.0, -1.0, -1.0), "full stick")
        turned, turn_wire = plan_move([{"turn_deg": 90}])
        self.assertAlmostEqual(abs(turned["segments"][0]["speed"]["turn_deg_s"]), math.degrees(1.57), places=1)
        self.assertEqual(abs(turn_wire[0]["rx"]), 1.0)
        self.assertEqual(turned["warnings"], [])
        slower, slow_wire = plan_move([{"turn_deg": 10, "turn_speed_deg_s": 30}])
        self.assertAlmostEqual(slower["segments"][0]["speed"]["turn_deg_s"], 30, places=1)

    def test_combined_amounts_finish_together_as_an_arc(self):
        plan, wire = plan_move([{"forward_m": 2.0, "turn_deg": 90}])
        segment = plan["segments"][0]
        # The slower axis sets the time: 2 m at 1.0 m/s; the turn is spread over it.
        self.assertAlmostEqual(segment["motion_s"], 2.0, places=3)
        self.assertAlmostEqual(segment["speed"]["turn_deg_s"], 45.0, places=1)
        gentle, _ = plan_move([{"forward_m": 2.0, "turn_deg": 90, "speed_m_s": .5}])
        self.assertAlmostEqual(gentle["segments"][0]["motion_s"], 4.0, places=3)
        end = plan["predicted_body_displacement"]
        radius = 2.0 / (math.pi / 2)
        self.assertAlmostEqual(end["forward_m"], radius, places=2)
        self.assertAlmostEqual(end["left_m"], radius, places=2)
        self.assertAlmostEqual(end["turn_deg"], 90.0, places=1)

    def test_limits_are_applied_and_reported(self):
        plan, _ = plan_move([{"left_m": 1.0, "speed_m_s": 1.0}, {"turn_deg": 180, "turn_speed_deg_s": 200}])
        self.assertEqual(plan["segments"][0]["speed"]["left_m_s"], .5)
        self.assertIn("speed_limited", plan["segments"][0]["notes"])
        self.assertAlmostEqual(plan["segments"][1]["speed"]["turn_deg_s"], math.degrees(1.57), places=1)
        slow, _ = plan_move([{"forward_m": 3.0, "turn_deg": 8}])
        self.assertIn("low_speed_turn", slow["segments"][0]["notes"])
        self.assertTrue(slow["warnings"])

    def test_refusals_carry_a_code(self):
        for segments, code in (([], "invalid_move_segments"), ([{"turn_deg": 1}] * 4, "invalid_move_segments"),
                               ([{"forward_m": 0, "turn_deg": 0.1}], "empty_move_segment"),
                               ([{"forward_m": float("inf")}], "invalid_move_amount"),
                               ([{"forward_m": True}], "invalid_move_amount"),
                               ([{"forward_m": 1, "speed_m_s": 0}], "invalid_move_speed")):
            with self.subTest(segments=segments), self.assertRaises(MovePlanError) as caught:
                plan_move(segments)
            self.assertEqual(caught.exception.code, code)

    def test_prediction_turns_with_the_start_pose(self):
        plan, _ = plan_move([{"turn_deg": 90}, {"forward_m": 1.0}])
        path = predict_path({"x": 2.0, "y": 3.0, "yaw": math.pi / 2}, plan["segments"])
        self.assertAlmostEqual(path["end"]["x"], 1.0, places=6)
        self.assertAlmostEqual(path["end"]["y"], 3.0, places=6)
        self.assertAlmostEqual(path["end"]["yaw"], math.pi, places=6)
        self.assertEqual([end["index"] for end in path["segment_ends"]], [1, 2])

    def test_sonic_preserves_si_amounts_and_composes_segment_endpoints(self):
        plan, wire = plan_move([{"forward_m": .4, "turn_deg": 90}, {"left_m": .2}], "sonic")
        self.assertNotIn("ly", wire[0])
        self.assertAlmostEqual(wire[0]["turn_rad"], math.pi / 2)
        self.assertAlmostEqual(wire[0]["speed_m_s"], .25)
        self.assertAlmostEqual(plan["predicted_body_displacement"]["forward_m"], .2)
        path = predict_path({"x": 0.0, "y": 0.0, "yaw": 0.0}, plan["segments"])
        self.assertAlmostEqual(path["end"]["x"], .2)
        self.assertAlmostEqual(path["end"]["y"], 0)
        self.assertEqual(plan["tracking"], "odometry_pose")

    def test_sonic_rejects_amount_below_measurable_tolerance(self):
        with self.assertRaises(MovePlanError) as error:
            plan_move([{"forward_m": .015}], "sonic")
        self.assertEqual(error.exception.code, "direct_segment_below_odometry_tolerance")


if __name__ == "__main__":
    unittest.main()
