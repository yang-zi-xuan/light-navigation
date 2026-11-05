"""Crouch entry/exit flow without ROS initialization or motor publication."""
import unittest
from types import SimpleNamespace

import numpy as np

from g1_multi_policy import G1MultiPolicyNode
from instinct_onboard.agents.multi_policy import MultiPolicyController, MultiPolicyState
from instinct_onboard.crouch import CrouchPosture, limit_posture_velocity
from instinct_onboard.target_joint_state import TargetJointState


class Agent:
    def __init__(self):
        self.posture_command = np.zeros((1, 2), dtype=np.float32)

    def ready(self):
        return True, "ready"

    def update_observation(self, **kwargs):
        pass

    def infer(self):
        return TargetJointState(*(np.zeros(29, dtype=np.float32) for _ in range(5)))


class CrouchFlowTests(unittest.TestCase):
    def make_node(self):
        agents = {name: Agent() for name in ("lsio", "crouch")}
        controller = MultiPolicyController(agents, "lsio")
        node = SimpleNamespace(
            agents=agents, controller=controller, crouch_posture=CrouchPosture(1.6), crouch_exit=None,
            cold_start_complete=True,
            config={"control_frequency_hz": 50, "policies": {
                "lsio": {"type": "leggedlab"}, "crouch": {"type": "leggedlab", "posture": {
                    "low_speed_limit": .35, "low_yaw_limit": .2}}}},
            _handle_switch_buttons=lambda: None,
            _command=lambda: np.array([1, .5, 1], dtype=np.float32),
            refresh_camera_data=lambda: None,
            send_target_joint_state=lambda target: True,
            _record_control_latency=lambda started: None,
        )
        node._request_switch = lambda policy: G1MultiPolicyNode._request_switch(node, policy)
        node.tick = lambda: G1MultiPolicyNode._control_tick(node)
        return node

    def test_enter_hold_and_exit(self):
        node = self.make_node()
        node._request_switch("crouch")
        for _ in range(30):
            node.tick()
            np.testing.assert_array_equal(node.agents["crouch"].posture_command, [[0, 0]])
        self.assertEqual(node.controller.current_policy, "crouch")
        for _ in range(80):
            node.tick()
        np.testing.assert_array_equal(node.agents["crouch"].posture_command, [[1, 0]])
        node.tick()
        np.testing.assert_allclose(node.base_velocity_cmd, [.35, 0, .2], atol=1e-6)
        node._request_switch("lsio")
        for _ in range(79):
            node.tick()
            self.assertEqual(node.controller.state, MultiPolicyState.ACTIVE)
            self.assertEqual(node.controller.current_policy, "crouch")
            np.testing.assert_array_equal(node.base_velocity_cmd, [0, 0, 0])
        node.tick()
        self.assertEqual(node.controller.target_policy, "lsio")
        np.testing.assert_array_equal(node.agents["crouch"].posture_command, [[0, 0]])
        for _ in range(29):
            node.tick()
        self.assertEqual(node.controller.current_policy, "lsio")

    def test_exit_during_lowering_finishes_continuous_ramps(self):
        node = self.make_node()
        node._request_switch("crouch")
        for _ in range(70):
            node.tick()
        node._request_switch("lsio")
        for _ in range(40):
            node.tick()
            self.assertIsNone(node.controller.target_policy)
        np.testing.assert_array_equal(node.agents["crouch"].posture_command, [[1, 0]])
        for _ in range(80):
            node.tick()
        self.assertEqual(node.controller.target_policy, "lsio")

    def test_velocity_limits(self):
        command = np.array([-.5, .5, -1.5], np.float32)
        np.testing.assert_allclose(limit_posture_velocity(command, 1, .35, .2), [0, 0, -.2], atol=1e-6)
        np.testing.assert_array_equal(limit_posture_velocity(command, 0, .35, .2), command)


if __name__ == "__main__":
    unittest.main()
