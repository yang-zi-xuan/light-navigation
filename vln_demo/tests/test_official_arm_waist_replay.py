"""Offline replay of the G1 left arm's elevator panel approach."""
import unittest

import numpy as np

from agent_harness.arm_kinematics import ArmModel, rotation_vector, rpy_matrix
from agent_harness.official_arm_ik_worker import _plan


class OfficialArmWaistReplayTests(unittest.TestCase):
    def test_dfq_pelvis_pose_after_waist_twist(self):
        model = ArmModel.load("inspire_dfq")
        # Rounded joint snapshot from the panel approach just before the
        # tracking stop. Keep the opposite arm held, as the outlet does.
        nominal = np.array([
            0.001393, -0.002166, -0.035742,
            -0.619882, 1.106848, 0.058077, -0.106931, -1.324538, 1.329878, 0.112958,
            0.290174, -0.216255, 0.029373, 0.992246, -0.161092, 0.046523, 0.018528,
        ])
        observed = nominal.copy()
        observed[:3] = [0.003147, -0.058930, 0.062578]
        goal = np.array([0.308, 0.240, 0.246])
        orientation = np.radians([0.0, 35.0, -15.0])
        self.assertGreater(np.linalg.norm(model.arm(observed, "left")["tool"] - goal), 0.04)

        result = _plan({
            "end_effector": "inspire_dfq",
            "side": "left",
            "q_command": observed.tolist(),
            "target": goal.tolist(),
            "orientation_rpy_rad": orientation.tolist(),
            "speed_m_s": 0.15,
            "correction": True,
        })
        planned = np.array(result["plan"]["q_end"])
        hand = model.arm(planned, "left")
        self.assertLess(np.linalg.norm(hand["tool"] - goal), 0.002)
        self.assertLess(np.linalg.norm(rotation_vector(rpy_matrix(orientation) @ hand["rotation"].T)), 0.01)
        np.testing.assert_array_equal(planned[:3], observed[:3])
        np.testing.assert_array_equal(planned[10:], observed[10:])


if __name__ == "__main__":
    unittest.main()
