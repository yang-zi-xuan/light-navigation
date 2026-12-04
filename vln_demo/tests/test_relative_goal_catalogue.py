"""The public relative-goal schema follows the selected controller and method."""
import unittest

from jsonschema import Draft202012Validator

from agent_harness.codex_tools import catalogue


class RelativeGoalCatalogueTests(unittest.TestCase):
    def test_conditional_arguments_and_sonic_distance(self):
        for controller in ("custom", "official", "sonic"):
            tools = catalogue("none", controller)[1]
            schema = tools["robot_relative_goal"]["inputSchema"]
            Draft202012Validator.check_schema(schema)
            valid = Draft202012Validator(schema).is_valid
            base = {"request_id": "s1", "reason": "test", "forward_m": .2}
            direct = dict(base, method="direct", observation_token="s0")
            lidar = dict(base, method="lidar")
            with self.subTest(controller=controller):
                self.assertTrue(valid(direct))
                self.assertTrue(valid(dict(direct, speed_m_s=.15)))
                self.assertFalse(valid(dict(base, method="direct")))
                self.assertTrue(valid(lidar))
                self.assertTrue(valid(dict(lidar, observation_token="s0")))
                self.assertFalse(valid(dict(lidar, speed_m_s=.15)))
                self.assertTrue(valid(dict(lidar, forward_m=3)))
                self.assertTrue(valid(dict(direct, forward_m=2)))
                self.assertEqual(valid(dict(direct, forward_m=3)), controller != "sonic")
                self.assertEqual(valid(dict(direct, left_m=-3)), controller != "sonic")


if __name__ == "__main__":
    unittest.main()
