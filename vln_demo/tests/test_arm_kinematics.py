"""Arm forward kinematics and body clearances; pure numpy, no hardware."""
import json
import copy
import math
from pathlib import Path
import unittest

import numpy as np

from agent_harness.arm_kinematics import (ARM, JOINTS, MODEL_PATH, OTHER_ARM, SIDES, ArmModel, PathClearance,
                                          axis_rotation, matrix_rpy, point_box, point_segment, quat_matrix,
                                          rotation_at_fraction, rotation_vector, rpy_matrix, segment_samples)

FIXTURE = MODEL_PATH.parents[1] / 'test/fixtures/arm_kinematics_cases.json'
# Torso origin in the pelvis frame with the waist at zero (waist_roll offset in the model).
TORSO = np.array([-0.0039635, 0.0, 0.044])


def pose(**joints):
    model = ArmModel.load()
    q = np.zeros(JOINTS)
    for name, value in joints.items():
        q[model.motor_order.index(name)] = value
    return q


class ArmKinematicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = ArmModel.load()

    def test_model_file_is_complete_and_names_its_source(self):
        data = json.loads(MODEL_PATH.read_text(encoding='utf-8'))
        self.assertEqual(data['source']['model'], 'g1_29dof_rev_1_0')
        self.assertEqual(len(data['motor_order']), JOINTS)
        self.assertEqual((data['first_motor_index'], data['weight_motor_index']), (12, 29))
        self.assertEqual(data['motor_order'][:4], ['waist_yaw', 'waist_roll', 'waist_pitch', 'left_shoulder_pitch'])
        self.assertEqual(data['motor_order'][-1], 'right_wrist_yaw')
        self.assertEqual(set(data['end_effectors']), {'rubber_hand', 'dex3', 'inspire_dfq'})
        # Nothing in this file has been checked against the real robot yet; it says so itself.
        self.assertFalse(data['end_effectors']['dex3']['confirmed_on_robot'])
        for volume in data['keep_out']:
            self.assertIn(volume['frame'], ('torso', 'pelvis'))
            self.assertIn(volume['shape'], ('capsule', 'sphere', 'box'))
            self.assertTrue(volume['basis'])
        with self.assertRaises(ValueError):
            ArmModel.load('gripper')

    def test_palm_position_matches_values_derived_independently_from_the_source_model(self):
        for sign, side in ((1, 'left'), (-1, 'right')):
            zero = self.model.tool_position(np.zeros(JOINTS), side) - TORSO
            np.testing.assert_allclose(zero, [0.2837, sign * 0.1486, 0.0512], atol=1e-4)
        bent = pose(left_shoulder_pitch=.35, left_shoulder_roll=.18, left_elbow=.87,
                    right_shoulder_pitch=.35, right_shoulder_roll=-.18, right_elbow=.87)
        np.testing.assert_allclose(self.model.tool_position(bent, 'left') - TORSO, [0.0328, 0.2288, -0.1744], atol=1e-4)
        np.testing.assert_allclose(self.model.tool_position(bent, 'right') - TORSO, [0.0328, -0.2288, -0.1744], atol=1e-4)

    def test_left_and_right_arms_mirror_each_other(self):
        rng = np.random.default_rng(3)
        mirror = np.array([1, -1, -1, 1, -1, 1, -1])      # pitch joints keep their sign, roll and yaw flip
        for _ in range(20):
            q = np.zeros(JOINTS)
            left = rng.uniform(-1, 1, ARM)
            q[self.model.arm_slice('left')] = left
            q[self.model.arm_slice('right')] = left * mirror
            a, b = self.model.tool_position(q, 'left'), self.model.tool_position(q, 'right')
            # The source model's two shoulders differ by 0.01 mm in y and 0.03 mrad in tilt.
            np.testing.assert_allclose(a * [1, -1, 1], b, atol=2e-4)

    def test_waist_moves_both_hands_and_single_joints_move_the_expected_way(self):
        base = pose(left_elbow=.5, right_elbow=.5)
        hand = self.model.tool_position(base, 'left')
        turned = base.copy(); turned[0] = math.pi / 2          # waist yaw left by 90 degrees
        np.testing.assert_allclose(self.model.tool_position(turned, 'left'),
                                   [-hand[1], hand[0], hand[2]], atol=5e-3)
        raised = base.copy(); raised[self.model.motor_order.index('left_shoulder_pitch')] = -0.5
        self.assertGreater(self.model.tool_position(raised, 'left')[2], hand[2] + 0.05,
                           'negative shoulder pitch raises the hand forward and up')
        out = base.copy(); out[self.model.motor_order.index('left_shoulder_roll')] = 0.6
        self.assertGreater(self.model.tool_position(out, 'left')[1], hand[1] + 0.05,
                           'positive left shoulder roll moves the hand outward')
        # The right arm does not move when only left joints change.
        np.testing.assert_allclose(self.model.tool_position(raised, 'right'), self.model.tool_position(base, 'right'))

    def test_jacobian_matches_finite_differences(self):
        rng = np.random.default_rng(11)
        for _ in range(50):
            q = rng.uniform(self.model.lower, self.model.upper)
            for side in SIDES:
                jacobian = self.model.jacobian(q, side)
                self.assertEqual(jacobian.shape, (3, ARM))
                first = self.model.arm_slice(side).start
                for index in range(ARM):
                    step = np.zeros(JOINTS); step[first + index] = 1e-6
                    numeric = (self.model.tool_position(q + step, side) - self.model.tool_position(q - step, side)) / 2e-6
                    np.testing.assert_allclose(jacobian[:, index], numeric, atol=1e-7)

    def test_so3_log_and_fixed_axis_rpy_at_singularities(self):
        for pitch in (-np.pi / 2, np.pi / 2, np.pi / 2 - 1e-8):
            rotation = rpy_matrix([.4, pitch, -.7])
            expected = axis_rotation([0, 0, 1], -.7) @ axis_rotation([0, 1, 0], pitch) @ axis_rotation([1, 0, 0], .4)
            np.testing.assert_allclose(rotation, expected)
            np.testing.assert_allclose(rpy_matrix(matrix_rpy(rotation)), expected, atol=1e-8)
        axis = np.array([1., -2., 3.]) / np.sqrt(14)
        for angle in (0., 1e-10, np.pi - 1e-9, np.pi, np.pi + 1e-9):
            rotation = axis_rotation(axis, angle)
            vector = rotation_vector(rotation)
            self.assertLessEqual(np.linalg.norm(vector), np.pi + 1e-12)
            np.testing.assert_allclose(rotation_at_fraction(np.eye(3), vector, 1.), rotation, atol=1e-12)
        # Across the +/-pi RPY boundary the shortest arc is two degrees.
        start, end = (rpy_matrix([0, 0, np.deg2rad(angle)]) for angle in (179, -179))
        np.testing.assert_allclose(rotation_vector(end @ start.T), [0, 0, np.deg2rad(2)], atol=1e-12)

    def test_spatial_angular_jacobian_matches_body_frame_fk_differences(self):
        q = np.random.default_rng(37).uniform(self.model.lower, self.model.upper)
        for side in SIDES:
            arm = self.model.arm(q, side)
            jacobian = self.model.arm_pose_jacobian(arm)
            np.testing.assert_array_equal(jacobian[:3], self.model.jacobian(q, side))
            for i in range(ARM):
                step = q.copy()
                step[self.model.arm_slice(side).start + i] += 1e-6
                after = self.model.arm(step, side)["rotation"]
                numeric = rotation_vector(after @ arm["rotation"].T) / 1e-6
                np.testing.assert_allclose(jacobian[3:, i], numeric, atol=1e-8)

    def test_end_effector_profile_moves_the_tool_point_not_the_arm(self):
        dex3 = ArmModel.load('dex3')
        q = pose(left_elbow=.8)
        rubber_arm, dex_arm = self.model.arm(q, 'left'), dex3.arm(q, 'left')
        np.testing.assert_allclose(rubber_arm['wrist'], dex_arm['wrist'])
        self.assertAlmostEqual(float(np.linalg.norm(rubber_arm['tool'] - rubber_arm['wrist'])), 0.08)
        self.assertAlmostEqual(float(np.linalg.norm(dex_arm['tool'] - dex_arm['wrist'])), 0.085)
        self.assertGreater(dex3.hand_radius, self.model.hand_radius)

    def test_joint_limits_carry_the_margin(self):
        elbow = self.model.motor_order.index('left_elbow')
        self.assertAlmostEqual(self.model.upper[elbow], 2.0944 - 0.03)
        self.assertAlmostEqual(self.model.lower[elbow], -1.0472 + 0.03)
        self.assertTrue(self.model.within_limits(np.zeros(JOINTS)))
        beyond = np.zeros(JOINTS); beyond[elbow] = 2.08
        self.assertFalse(self.model.within_limits(beyond))
        low, high = self.model.arm_limits('right')
        self.assertEqual((len(low), len(high)), (ARM, ARM))
        self.assertAlmostEqual(low[1], -2.2515 + 0.03)       # right shoulder roll mirrors the left

    def test_effort_limits_follow_motor_order_and_reject_invalid_models(self):
        np.testing.assert_array_equal(self.model.torque_limits,
            [88, 35, 35, 25, 25, 25, 25, 25, 5, 5, 25, 25, 25, 25, 25, 5, 5])
        old = copy.deepcopy(self.model.data)
        old['control'].pop('torque_limit_nm')
        np.testing.assert_array_equal(ArmModel(old).torque_limits,
            [5, 5, 5, 5, 5, 5, 5, 3, 3, 3, 5, 5, 5, 5, 3, 3, 3])
        for values in ([1.0] * 16, [0.0] * 17, [float('nan')] * 17, [float('inf')] * 17,
                       ['25'] * 17, [True] * 17):
            data = copy.deepcopy(self.model.data)
            data['control']['torque_limit_nm'] = values
            with self.assertRaises(ValueError):
                ArmModel(data)

    def test_side_clearance_cannot_be_masked_by_the_other_arm(self):
        model = ArmModel.load('inspire_dfq')
        q = np.array([.012388,-.035987,-.088245,.258224,.195834,-.015436,1.203312,
                      -.044989,.002888,.100703,.231547,-.168954,.021991,1.253119,.09404,.015783,-.119686])
        left, right, combined = model.clearances(q, 'left'), model.clearances(q, 'right'), model.clearances(q)
        self.assertNotAlmostEqual(right['lower_body'], left['lower_body'])
        self.assertAlmostEqual(combined['lower_body'], min(left['lower_body'], right['lower_body']))
        for key in combined:
            self.assertAlmostEqual(combined[key], min(left[key], right[key]))
        with self.assertRaises(ValueError):
            model.clearances(q, 'both')

    def test_reference_change_limits_are_explicit_complete_and_finite(self):
        expected = {'q_rad': .35, 'dq_rad_s': 1.0, 'tau_nm': 10.0, 'kp': 20.0, 'kd': 2.0}
        self.assertEqual(self.model.integration_reference_limits, expected)
        old = copy.deepcopy(self.model.data)
        old['control'].pop('integration_reference_change_limits')
        self.assertEqual(ArmModel(old).integration_reference_limits,
                         {'q_rad': .01, 'dq_rad_s': .05, 'tau_nm': .1, 'kp': 1e-4, 'kd': 1e-4})
        bad_limits = [None, {}, {**expected, 'extra': 1}]
        bad_limits += [{**expected, 'q_rad': value} for value in (0, -.35, True, '0.35', float('nan'), float('inf'))]
        for limits in bad_limits:
            data = copy.deepcopy(self.model.data)
            data['control']['integration_reference_change_limits'] = limits
            with self.assertRaises(ValueError):
                ArmModel(data)

    def test_integration_collision_policy_is_explicit_boolean_with_legacy_default(self):
        self.assertFalse(self.model.integration_measured_collision_check)
        data = copy.deepcopy(self.model.data)
        data['control'].pop('integration_measured_collision_check')
        self.assertTrue(ArmModel(data).integration_measured_collision_check)
        for value in (None, 0, 1, 'false', [], {}):
            data['control']['integration_measured_collision_check'] = value
            with self.assertRaises(ValueError):
                ArmModel(data)

    def test_integration_body_feedback_limits_are_required_and_positive(self):
        fields = {'integration_body_leg_velocity_rad_s': .75,
                  'integration_body_leg_displacement_rad': .40,
                  'integration_body_roll_pitch_absolute_rad': .60,
                  'integration_body_roll_pitch_change_rad': .25,
                  'integration_body_gyro_norm_rad_s': 1.05,
                  'integration_joint_velocity_violation_s': .50}
        for name, configured in fields.items():
            self.assertEqual(getattr(self.model, name), configured)
            old = copy.deepcopy(self.model.data)
            old['control'].pop(name)
            with self.assertRaisesRegex(ValueError, 'requires ' + name):
                ArmModel(old)
            for value in (None, 0, -.1, True, '0.75', [], {}, float('nan'), float('inf')):
                bad = copy.deepcopy(self.model.data)
                bad['control'][name] = value
                with self.assertRaises(ValueError):
                    ArmModel(bad)
        bad = copy.deepcopy(self.model.data)
        bad['control']['integration_joint_velocity_violation_s'] = .50001
        with self.assertRaises(ValueError):
            ArmModel(bad)

    def test_inspire_dfq_uses_wrist_local_link_envelopes_without_moving_the_tool(self):
        inspire = ArmModel.load('inspire_dfq')
        profile = inspire.data['end_effectors']['inspire_dfq']
        self.assertFalse(profile['confirmed_on_robot'])
        self.assertIn('inspire_hand_DFQ.urdf', profile['basis'])
        self.assertIn('157ff950351e5f535e03c5d85a16b7d594b3dbcc', profile['basis'])
        self.assertIn('不是实测抓取 TCP', profile['basis'])
        self.assertEqual(len(inspire.hand_capsules), 13)
        q = pose(left_elbow=.8, right_elbow=.8)
        for side in SIDES:
            arm, original = inspire.arm(q, side), self.model.arm(q, side)
            np.testing.assert_allclose(arm['wrist'], original['wrist'])
            capsules = inspire.capsules(q, side)
            self.assertEqual(len(capsules), 14)
            for (a, b, radius), (local_a, local_b, local_radius) in zip(capsules[1:], inspire.hand_capsules):
                np.testing.assert_allclose(a, arm['wrist'] + arm['rotation'] @ local_a)
                np.testing.assert_allclose(b, arm['wrist'] + arm['rotation'] @ local_b)
                self.assertEqual(radius, local_radius)
            self.assertAlmostEqual(np.linalg.norm(arm['tool'] - arm['wrist']),
                                   np.linalg.norm([.112275, 0, -.002017]))
        np.testing.assert_allclose(inspire.lower, self.model.lower)
        np.testing.assert_allclose(inspire.upper, self.model.upper)

    def test_hand_capsule_schema_rejects_bad_data_and_old_profiles_still_work(self):
        valid = {'a_m': [0., 0., 0.], 'b_m': [0.1, 0., 0.], 'radius_m': .02}
        bad = [None, [], [valid] * 65, [{}], [{**valid, 'extra': 1}]]
        bad += [[{**valid, 'radius_m': radius}] for radius in (0, -.1, True, '.1', float('nan'), float('inf'))]
        bad += [[{**valid, key: values}] for key in ('a_m', 'b_m')
                for values in ([0, 0], [0, 0, True], [0, 0, float('nan')], [0, 0, float('inf')])]
        for capsules in bad:
            data = copy.deepcopy(self.model.data)
            data['end_effectors']['inspire_dfq']['collision_capsules'] = capsules
            with self.assertRaises(ValueError):
                ArmModel(data, 'inspire_dfq')
        for name in ('rubber_hand', 'dex3'):
            model = ArmModel.load(name)
            self.assertEqual(len(model.capsules(np.zeros(JOINTS), 'left')), 2)

    def test_dfq_capsules_cover_the_official_link_bounds_in_both_wrist_frames(self):
        fixture = json.loads((FIXTURE.parent / 'inspire_dfq_collision_bounds.json').read_text(encoding='utf-8'))
        self.assertEqual(len(fixture['bounds']), 26)
        model = ArmModel.load('inspire_dfq')
        q = pose(waist_yaw=.2, waist_roll=.1, waist_pitch=-.1,
                 left_shoulder_pitch=.3, left_shoulder_roll=.2, left_elbow=.8, left_wrist_yaw=.4,
                 right_shoulder_pitch=.5, right_shoulder_roll=-.3, right_elbow=.7, right_wrist_yaw=-.2)
        for side in SIDES:
            arm, capsules = model.arm(q, side), model.capsules(q, side)
            for link in fixture['bounds']:
                a, b, radius = capsules[link['capsule_index'] + 1]
                for key in ('continuous_wrist_aabb_m', 'fine_sampled_wrist_aabb_m', 'fine_continuous_wrist_aabb_m'):
                    box = link[key]
                    for corner in range(8):
                        local = np.array([box[(corner >> axis) & 1][axis] for axis in range(3)])
                        world = arm['wrist'] + arm['rotation'] @ local
                        self.assertLessEqual(point_segment(world, a, b), radius + 1e-10)

    def test_dfq_link_geometry_removes_the_old_false_overlap_but_still_blocks_the_body(self):
        model = ArmModel.load('inspire_dfq')
        old = copy.deepcopy(model.data)
        old['end_effectors']['inspire_dfq'].pop('collision_capsules')
        old_model = ArmModel(old, 'inspire_dfq')
        q = np.array([.012146,-.036253,-.087215,.254749,.184030,-.015520,1.203851,
                      -.044605,.000731,.102897,.232374,-.164723,.029170,1.252040,
                      .076495,.015376,-.126889])
        self.assertLess(old_model.clearances(q, 'left')['lower_body'], -.03)
        self.assertGreater(model.clearances(q, 'left')['lower_body'], 0)
        chest = pose(left_shoulder_yaw=-1.3, left_elbow=-.6)
        self.assertLess(model.clearances(chest, 'left')['torso'], 0)
        together = pose(left_shoulder_yaw=-.8, right_shoulder_yaw=.8)
        self.assertLess(model.clearances(together)[OTHER_ARM], 0)

    def test_geometry_helpers(self):
        a, b = np.array([0., 0., 0.]), np.array([1., 0., 0.])
        self.assertAlmostEqual(point_segment(np.array([.5, 2., 0.]), a, b), 2.0)
        self.assertAlmostEqual(point_segment(np.array([-3., 4., 0.]), a, b), 5.0)       # beyond the start
        self.assertAlmostEqual(point_segment(np.array([1., 0., 0.]), a, a), 1.0)        # a degenerate segment
        low, high = np.array([0., 0., 0.]), np.array([1., 2., 3.])
        self.assertAlmostEqual(point_box(np.array([2., 1., 1.]), low, high), 1.0)
        self.assertAlmostEqual(point_box(np.array([2., 3., 1.]), low, high), math.sqrt(2))
        self.assertAlmostEqual(point_box(np.array([.2, 1., 1.]), low, high), -0.2)       # depth when inside
        self.assertEqual(len(segment_samples(a, b, 0.25)), 5)
        self.assertEqual(len(segment_samples(a, a, 0.25)), 2)
        np.testing.assert_allclose(quat_matrix([1, 0, 0, 0]), np.eye(3))
        np.testing.assert_allclose(axis_rotation(np.array([0., 0., 1.]), math.pi / 2) @ [1, 0, 0], [0, 1, 0], atol=1e-12)

    def test_natural_poses_are_clear_and_poses_inside_the_body_are_not(self):
        for name, q in (('zero', np.zeros(JOINTS)),
                        ('bent', pose(left_shoulder_pitch=.35, left_shoulder_roll=.18, left_elbow=.87,
                                      right_shoulder_pitch=.35, right_shoulder_roll=-.18, right_elbow=.87))):
            with self.subTest(pose=name):
                self.assertGreaterEqual(min(self.model.clearances(q).values()), 0.0)
        # In the zero pose the upper arm hangs and the forearm points forward. Negative
        # left shoulder yaw swings the forearm inward; a negative elbow angle raises it.
        chest = pose(left_shoulder_yaw=-1.3, left_elbow=-0.6)
        clearances = self.model.clearances(chest)
        self.assertLess(clearances['torso'], -0.05, clearances)
        self.assertLess(clearances['chest_devices'], -0.05, clearances)
        self.assertGreater(clearances['lower_body'], 0.0, clearances)
        # Both forearms swung inward until the hands meet in front of the body.
        together = pose(left_shoulder_yaw=-0.8, right_shoulder_yaw=0.8)
        self.assertLess(self.model.clearances(together)[OTHER_ARM], -0.05)
        # Arms hanging beside the hips, as the robot stands in standby: the hands rest
        # against the thighs, inside the lower-body volume by a little.
        hanging = pose(left_elbow=1.35, right_elbow=1.35)
        self.assertLess(self.model.clearances(hanging)['lower_body'], 0.0)
        self.assertGreater(self.model.clearances(hanging)['lower_body'], -0.05)
        self.assertEqual(list(self.model.clearances(chest)),
                         ['torso', 'head', 'chest_devices', 'lower_body', OTHER_ARM])

    def test_a_path_may_leave_a_volume_it_starts_in_but_never_enter_or_go_deeper(self):
        path = PathClearance({'torso': 0.05, 'lower_body': -0.02})
        self.assertIsNone(path.step({'torso': 0.05, 'lower_body': -0.01}))
        self.assertEqual(path.step({'torso': 0.05, 'lower_body': -0.03}), 'lower_body')
        self.assertIsNone(path.step({'torso': 0.05, 'lower_body': 0.01}))
        self.assertEqual(path.step({'torso': 0.05, 'lower_body': -0.001}), 'lower_body')
        self.assertEqual(path.step({'torso': -0.01, 'lower_body': 0.02}), 'torso')
        both = PathClearance({'torso': 0.1, 'head': 0.1})
        self.assertEqual(both.step({'torso': -0.01, 'head': -0.05}), 'head')

    def test_shared_fixture_pins_this_implementation_and_the_outlets(self):
        fixture = json.loads(FIXTURE.read_text(encoding='utf-8'))
        self.assertGreaterEqual(len(fixture['cases']), 20)
        models = {name: ArmModel.load(name) for name in ('rubber_hand', 'dex3', 'inspire_dfq')}
        for case in fixture['cases']:
            model, q = models[case['end_effector']], np.array(case['q'])
            for side in SIDES:
                arm = model.arm(q, side)
                for name in ('shoulder', 'elbow', 'wrist', 'tool', 'tip'):
                    np.testing.assert_allclose(arm[name], case[side][name], atol=1e-12)
            clearances = model.clearances(q)
            self.assertEqual(set(clearances), set(case['clearances']))
            for name, value in clearances.items():
                self.assertAlmostEqual(
                    value, case['clearances'][name], places=12,
                    msg='the model file changed: regenerate with tests/make_arm_kinematics_fixture.py')


if __name__ == '__main__':
    unittest.main()
