"""DFQ fingertip preflight through the public MCP runtime, using read-only fake telemetry."""
import unittest
from unittest.mock import Mock, patch

import numpy as np

from agent_harness.arm_kinematics import ArmModel, matrix_rpy, rpy_matrix
from agent_harness.arm_plan import ArmPlanError
from agent_harness.arm_preview import _aim
from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import validate
from agent_harness.inspire_dfq_index_plan import index_tip_in_wrist


class PreviewTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.model = ArmModel.load('inspire_dfq')
        self.arm = {'state': 'released', 'engaged': False, 'arm_motion_policy': 'joint_trajectory',
                    'end_effector': 'inspire_dfq', 'q': [0.] * 17, 'joint_state_age_s': .002}
        self.request = Mock(return_value={'arm': self.arm})
        self.runtime = RobotRuntime(request=self.request, controller='official')
        self.args = {'side': 'left', 'index_angle': 930}

    async def preview(self, **fields):
        result, _ = await self.runtime.call('robot_arm_preview', {**self.args, **fields})
        self.assertFalse(self.runtime.arm_engaged)
        self.assertFalse(self.runtime.records)
        for call in self.request.call_args_list:
            self.assertEqual(call.args[0], {'op': 'arm_state'})
        return result

    async def test_measured_tip_bends_and_each_hand_uses_its_mount(self):
        # Independent forward positions in the wrist frame, computed from
        # the official left/right URDF joints and the distal Link16 mesh.
        for side, expected in [('left', [.25322, -.01678, .02888]),
                               ('right', [.25307, .01745, .02889])]:
            wrist_tip, frame = index_tip_in_wrist(side, 930)
            np.testing.assert_allclose(wrist_tip, expected, atol=.0001)
            np.testing.assert_allclose(frame.T @ frame, np.eye(3), atol=1e-9)
            actual = await self.preview(side=side)
            hand = self.model.arm(self.arm['q'], side)
            expected_tip = hand['wrist'] + hand['rotation'] @ wrist_tip
            np.testing.assert_allclose(actual['current_fingertip']['xyz_m'], expected_tip, atol=1e-9)
            self.assertIsNone(actual['contact_confirmed'])
            self.assertNotIn('move_arguments', actual)
            closed = await self.preview(side=side, index_angle=0)
            self.assertGreater(np.linalg.norm(expected_tip - closed['current_fingertip']['xyz_m']), .05)

    async def test_official_plan_seed_and_arguments_from_target_fingertip(self):
        q_command = [.25] * 17
        self.arm.update(state='holding', engaged=True, q_cmd=q_command)
        seed = self.arm['q'][:3] + q_command[3:]
        endpoint = np.array(seed)
        endpoint[6] += .1
        hand = self.model.arm(endpoint, 'left')
        wrist_tip, frame = index_tip_in_wrist('left', 930)
        tip = hand['wrist'] + hand['rotation'] @ wrist_tip
        rpy = matrix_rpy(hand['rotation'])
        plan = {'q_start': seed, 'points': [endpoint[3:].tolist()], 'duration_s': 1.0, 'path_m': .02,
                'detour': False, 'detour_kind': 'none'}
        with patch('agent_harness.arm_preview.request_plan', return_value=plan) as planner:
            result = await self.preview(target=tip.tolist(), speed_m_s=.07,
                                        **dict(zip(('roll_deg', 'pitch_deg', 'yaw_deg'), np.degrees(rpy))))
        self.assertTrue(result['reachable'])
        self.assertEqual(planner.call_args.args[:3], ('inspire_dfq', seed, 'left'))
        np.testing.assert_allclose(planner.call_args.args[3], hand['tool'], atol=1e-9)
        move = result['move_arguments']
        validate('robot_arm_move', move, self.runtime.tools)
        self.assertEqual(move['speed_m_s'], .07)
        np.testing.assert_allclose([move[k] for k in 'xyz'], hand['tool'], atol=1e-9)
        np.testing.assert_allclose(result['path']['planned_end_xyz_m'], tip, atol=1e-9)
        actual_hand = self.model.arm(self.arm['q'], 'left')
        actual_direction = actual_hand['rotation'] @ frame[:, 0]
        np.testing.assert_allclose(result['current_fingertip']['direction_body'], actual_direction, atol=1e-9)

    async def test_invalid_data_cannot_create_move_arguments(self):
        target = {'target': [.4, .2, .3], 'approach_body': [1, 0, 0]}
        for change, error in [({'end_effector': 'dex3'}, 'inspire_dfq_required'),
                              ({'joint_state_age_s': .3}, 'joint_state_unavailable'),
                              ({'state': 'moving'}, 'arm_busy'), ({'q': [float('nan')] * 17}, 'joint_state_unavailable')]:
            with self.subTest(change=change), patch.dict(self.arm, change):
                result = await self.preview(**target)
                self.assertEqual(result['error'], error)
                self.assertIsNone(result['reachable'])
                self.assertNotIn('move_arguments', result)
        for fields in [{'approach_body': [1, 0, 0]}, {**target, 'roll_deg': 0, 'pitch_deg': 0, 'yaw_deg': 0}]:
            result = await self.preview(**fields)
            self.assertFalse(result['ok'])
        result = await self.preview(target=target['target'], approach_body=[0, 0, 0])
        self.assertEqual(result['error'], 'invalid_approach_direction')

    async def test_already_at_target_requires_the_measured_fingertip_at_target(self):
        measured = await self.preview()
        target = measured['current_fingertip']['xyz_m']
        with patch('agent_harness.arm_preview.request_plan', side_effect=ArmPlanError('empty_arm_move')):
            arrived = await self.preview(target=target)
            self.assertTrue(arrived['reachable'])
            self.assertFalse(arrived['move_required'])
            self.assertNotIn('move_arguments', arrived)
            self.arm.update(engaged=True, state='holding', q_cmd=[.1] * 17)
            tracking = await self.preview(target=np.add(target, [.04, 0, 0]).tolist())
            self.assertIsNone(tracking['reachable'])
            self.assertNotIn('move_arguments', tracking)

    async def test_aim_and_bounded_planner_rejection_preserve_evidence(self):
        target = [.42, .2, .35]
        for error, reachable in [('official_ik_unavailable', None), ('path_through_body', False)]:
            with patch('agent_harness.arm_preview.request_plan', side_effect=ArmPlanError(error)) as planner:
                result = await self.preview(target=target, approach_body=[-1, 0, 0])
            self.assertEqual(result['error'], error)
            self.assertIs(result['reachable'], reachable)
            self.assertIn('current_fingertip', result)
            self.assertNotIn('move_arguments', result)
            rotation = rpy_matrix(planner.call_args.kwargs['orientation_rpy_rad'])
            tip, tip_frame = index_tip_in_wrist('left', 930)
            np.testing.assert_allclose(rotation @ tip_frame[:, 0], [-1, 0, 0], atol=1e-9)
            np.testing.assert_allclose(planner.call_args.args[3] + rotation @ (tip - self.model.tool), target)
        np.testing.assert_allclose(_aim(np.eye(3), np.array([1, 0, 0]), [-1, 0, 0])[:, 0],
                                   [-1, 0, 0], atol=1e-9)
