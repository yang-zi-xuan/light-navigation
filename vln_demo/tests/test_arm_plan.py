"""Straight-line hand moves: inverse kinematics, timing and refusals; pure numpy."""
import math
import copy
import unittest
from unittest.mock import patch

import numpy as np

from agent_harness.arm_kinematics import (ARM, JOINTS, WAIST, ArmModel, matrix_rpy, rotation_at_fraction,
                                          rotation_vector, rpy_matrix)
from agent_harness.arm_plan import (DEFAULT_SPEED_M_S, JOINT_SPEED_SHARE, MAX_SPEED_M_S, POSITION_TOLERANCE_M,
                                    ArmPlanError, check_path, interpolate, plan_arm_move, ready_point,
                                    rest_posture, solve_position)
from agent_harness import arm_plan

MIRROR = np.array([1, -1, -1, 1, -1, 1, -1])


def pose(model, **joints):
    q = np.zeros(JOINTS)
    for name, value in joints.items():
        q[model.motor_order.index(name)] = value
    return q


def full(plan):
    """The plan's waypoints as 17-joint configurations (the waist is held)."""
    waist = np.array(plan['q_start'][:WAIST])
    return [np.concatenate([waist, np.array(point)]) for point in plan['points']]


def line_distance(point, a, b):
    ab = b - a
    t = min(1.0, max(0.0, float((point - a) @ ab) / float(ab @ ab)))
    return float(np.linalg.norm(point - (a + t * ab)))


class ArmPlanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = ArmModel.load()
        # Forearms forward, elbows at the sides: clear of every body volume.
        cls.forward = np.zeros(JOINTS)
        # Arms hanging beside the hips, as the robot stands.
        cls.hanging = pose(cls.model, left_shoulder_pitch=.115, left_shoulder_roll=.084, left_elbow=1.353,
                           right_shoulder_pitch=.076, right_shoulder_roll=-.088, right_elbow=1.365)
        cls.dfq = ArmModel.load('inspire_dfq')
        legacy = copy.deepcopy(cls.dfq.data)
        legacy['end_effectors']['inspire_dfq'].pop('collision_capsules')
        cls.legacy_dfq = ArmModel(legacy, 'inspire_dfq')
        cls.dfq_start = np.array([.012388, -.035987, -.088245, .258224, .195834, -.015436, 1.203312,
                                  -.044989, .002888, .100703, .231547, -.168954, .021991, 1.253119,
                                  .09404, .015783, -.119686])

    def test_hand_follows_a_straight_line_to_the_target(self):
        target = np.array([0.35, 0.2, 0.3])
        plan = plan_arm_move(self.model, self.forward, 'left', target)
        start = self.model.tool_position(self.forward, 'left')
        points = full(plan)
        self.assertNotIn('via', plan)
        self.assertEqual(plan['side'], 'left')
        self.assertEqual(plan['target'], [0.35, 0.2, 0.3])
        np.testing.assert_allclose(plan['start'], start, atol=6e-4)
        self.assertAlmostEqual(plan['distance_m'], float(np.linalg.norm(target - start)), places=3)
        np.testing.assert_allclose(plan['q_end'], points[-1])
        self.assertLessEqual(float(np.linalg.norm(self.model.tool_position(points[-1], 'left') - target)),
                             POSITION_TOLERANCE_M)
        previous, progress = self.forward, 0.0
        for q, seconds in zip(points, plan['dt']):
            hand = self.model.tool_position(q, 'left')
            self.assertLess(line_distance(hand, start, target), 0.003, 'the hand left the straight line')
            along = float((hand - start) @ (target - start)) / float(np.linalg.norm(target - start))
            self.assertGreater(along, progress, 'the hand moved backwards along the line')
            progress = along
            self.assertTrue(self.model.within_limits(q))
            # Between waypoints too: sampled joint-linear, as the outlet executes it.
            for between in interpolate(previous, q, 0.02):
                self.assertLess(line_distance(self.model.tool_position(between, 'left'), start, target), 0.004)
            self.assertLessEqual(float(np.max(np.abs(q - previous))) / seconds,
                                 self.model.data['limits']['max_joint_speed_rad_s'] * JOINT_SPEED_SHARE + 1e-6)
            previous = q
        self.assertLessEqual(len(points), self.model.data['limits']['max_points'])
        self.assertAlmostEqual(sum(plan['dt']), plan['duration_s'], places=2)
        self.assertEqual(check_path(self.model, self.forward, points), (None, None))

    def test_only_the_commanded_arm_moves(self):
        plan = plan_arm_move(self.model, self.hanging, 'left', [0.3, 0.25, 0.1])
        right = self.model.arm_slice('right')
        for q in full(plan):
            np.testing.assert_array_equal(q[right], self.hanging[right])
            np.testing.assert_array_equal(q[:WAIST], self.hanging[:WAIST])
        self.assertEqual(len(plan['points'][0]), 2 * ARM)
        np.testing.assert_array_equal(plan['q_start'], self.hanging)

    def test_relative_replacement_uses_measured_palm_without_a_command_jump(self):
        measured = pose(self.dfq, waist_yaw=0.1, right_elbow=0.8)
        commanded = pose(self.dfq, waist_yaw=0.2, right_elbow=1.1)
        arm = {'q': measured.tolist(), 'q_cmd': commanded.tolist(), 'joint_state_age_s': 0.001}
        offset, rpy = [0.04, 0.01, -0.02], [0.1, 0.0, -0.15]
        palm = self.dfq.arm(measured, 'right')
        xyz, angles = arm_plan.measured_relative_target(arm, self.dfq, 'right', offset, rpy)
        np.testing.assert_allclose(xyz, palm['tool'] + offset)
        np.testing.assert_allclose(rpy_matrix(angles), rpy_matrix(rpy) @ palm['rotation'], atol=1e-12)
        seed = arm_plan.planning_seed(arm, self.dfq)
        np.testing.assert_array_equal(seed[WAIST:], commanded[WAIST:])
        np.testing.assert_array_equal(seed[:WAIST], measured[:WAIST])
        self.assertIsNone(arm_plan.measured_relative_target(arm, self.dfq, 'right', offset, None)[1])
        arm['joint_state_age_s'] = 10
        with self.assertRaisesRegex(ArmPlanError, 'joint_state_unavailable'):
            arm_plan.measured_relative_target(arm, self.dfq, 'right', offset, rpy)

    def test_relative_moves_offset_the_commanded_hand_position(self):
        start = self.model.tool_position(self.forward, 'right')
        plan = plan_arm_move(self.model, self.forward, 'right', [0.0, -0.05, 0.08], relative=True)
        np.testing.assert_allclose(plan['target'], start + [0.0, -0.05, 0.08], atol=6e-4)
        np.testing.assert_allclose(self.model.tool_position(np.array(plan['q_end']), 'right'),
                                   start + [0.0, -0.05, 0.08], atol=POSITION_TOLERANCE_M)
        # A second relative step starts where the first one was commanded to end.
        again = plan_arm_move(self.model, plan['q_end'], 'right', [0.0, -0.05, 0.08], relative=True)
        np.testing.assert_allclose(again['target'], start + [0.0, -0.10, 0.16], atol=2.5e-3)

    def test_absolute_pose_and_relative_rotation_in_place_on_both_arms(self):
        for side in ('left', 'right'):
            model = self.dfq
            q = np.zeros(JOINTS)
            q[:WAIST] = [.1, -.07, .08]
            mirror = np.ones(ARM) if side == 'left' else MIRROR
            q[model.arm_slice(side)] = np.array([-.4, .34, .15, .55, .2, -.14, .3]) * mirror
            start = model.arm(q, side)
            angles = np.array([.27, -.05, .11]) * ([1, 1, 1] if side == 'left' else [-1, 1, -1])
            expected = rpy_matrix(angles) @ start['rotation']
            self.assertGreater(np.linalg.norm(expected - start['rotation'] @ rpy_matrix(angles)), .03)
            for relative in (False, True):
                target = np.zeros(3) if relative else start['tool'] + [.014, .008, .012]
                rpy = angles if relative else matrix_rpy(expected)
                plan = plan_arm_move(model, q, side, target, relative=relative, orientation_rpy_rad=rpy)
                np.testing.assert_allclose(rpy_matrix(plan['target_rpy_rad']), expected, atol=1e-12)
                np.testing.assert_allclose(plan['target_xyz_m'], start['tool'] if relative else target, atol=1e-12)
                self.assertEqual(plan['detour_kind'], 'none')
                path = full(plan)
                displacement = rotation_vector(expected @ start['rotation'].T)
                self.assertGreater(len(path), 1)
                goal = start['tool'] if relative else target
                previous = q
                for i, (point, dt) in enumerate(zip(path, plan['dt']), start=1):
                    fraction = i / len(path)
                    arm = model.arm(point, side)
                    waypoint = rotation_at_fraction(start['rotation'], displacement, fraction)
                    self.assertLess(np.linalg.norm(rotation_vector(waypoint @ arm['rotation'].T)), arm_plan.ORIENTATION_TOLERANCE_RAD)
                    self.assertLess(np.linalg.norm(arm['tool'] - (start['tool'] + fraction * (goal - start['tool']))), POSITION_TOLERANCE_M)
                    if relative:
                        for sample in interpolate(previous, point, .01):
                            self.assertLess(np.linalg.norm(model.tool_position(sample, side) - goal), POSITION_TOLERANCE_M)
                    self.assertLessEqual(np.max(np.abs(point - previous)) / dt,
                                         model.data['limits']['max_joint_speed_rad_s'] * JOINT_SPEED_SHARE + 1e-9)
                    previous = point
                self.assertEqual(check_path(model, q, path), (None, None))

    def test_an_unreachable_pose_at_a_reachable_position_is_refused(self):
        model = self.dfq
        q = self.forward.copy()
        q[model.arm_slice('left')] = [-.9, .25, 0, .65, 0, 0, 0]
        # Point already reached. Flipping the tool requires a wrist origin beyond total link length.
        target = model.tool_position(q, 'left')
        with self.assertRaises(ArmPlanError) as raised:
            plan_arm_move(model, q, 'left', target, orientation_rpy_rad=[0, 0, np.pi])
        self.assertEqual(raised.exception.code, 'target_unreachable')

    def test_joint_space_fallback_preserves_the_pose_goal(self):
        model = self.dfq
        q = self.forward.copy()
        q[model.arm_slice('left')] = [-.4, .34, .15, .55, .2, -.14, .3]
        target = model.arm(q, 'left')
        angles = [.06, -.10, .15]
        direct = ArmPlanError('target_unreachable', nearest_reachable=target['tool'].tolist())
        with patch.object(arm_plan, '_line', side_effect=direct), patch.object(arm_plan, '_MAX_GOALS', 1):
            plan = plan_arm_move(model, q, 'left', [.015, 0, .008], relative=True, orientation_rpy_rad=angles)
        self.assertEqual(plan['detour_kind'], 'joint_space')
        reached = model.arm(plan['q_end'], 'left')
        self.assertLess(np.linalg.norm(reached['tool'] - target['tool'] - [.015, 0, .008]), POSITION_TOLERANCE_M)
        error = rotation_vector(rpy_matrix(angles) @ target['rotation'] @ reached['rotation'].T)
        self.assertLess(np.linalg.norm(error), arm_plan.ORIENTATION_TOLERANCE_RAD)

    def test_in_place_rotation_refuses_a_joint_detour_that_translates_the_hand(self):
        model = self.dfq
        q = self.forward.copy()
        q[model.arm_slice('left')] = [-.4, .34, .15, .55, .2, -.14, .3]
        args = dict(relative=True, orientation_rpy_rad=[.27, -.05, .11])
        plan = plan_arm_move(model, q, 'left', [0, 0, 0], **args)
        wander = q.copy()
        wander[model.arm_slice('left').start] += .4
        path = [wander, np.array(plan['q_end'])]
        self.assertFalse(arm_plan._SearchChecks(model, 'left', model.tool_position(q, 'left'), POSITION_TOLERANCE_M).path(q, path))
        with patch.object(arm_plan, '_line', return_value=(path, [])), \
                patch.object(arm_plan, 'ready_point', side_effect=AssertionError('unexpected retreat')), \
                patch.object(arm_plan, '_joint_detour', return_value=(path, True, None)), self.assertRaises(ArmPlanError) as raised:
            plan_arm_move(model, q, 'left', [0, 0, 0], **args)
        self.assertEqual(raised.exception.code, 'arm_rotation_position_drift')

    def test_dfq_in_place_yaw_uses_a_feasible_branch_without_leaving_the_palm_position(self):
        model = self.dfq
        q = pose(model, left_elbow=.3, right_elbow=.3)
        start = model.arm(q, 'left')
        rpy = [0, 0, math.radians(15)]
        plan = plan_arm_move(model, q, 'left', [0, 0, 0], relative=True, orientation_rpy_rad=rpy)
        previous = q
        for point in full(plan):
            for sample in interpolate(previous, point, .005):
                self.assertLess(np.linalg.norm(model.tool_position(sample, 'left') - start['tool']), POSITION_TOLERANCE_M)
            previous = point
        end = model.arm(previous, 'left')
        self.assertLess(np.linalg.norm(rotation_vector(rpy_matrix(rpy) @ start['rotation'] @ end['rotation'].T)),
                        arm_plan.ORIENTATION_TOLERANCE_RAD)

    def test_orientation_requires_three_finite_angles(self):
        for bad in ([0, 0], [0, 0, np.nan], [0, float('inf'), 0], ['0', 0, 0], [0, False, 0], '123'):
            with self.subTest(bad=bad), self.assertRaises(ArmPlanError) as raised:
                plan_arm_move(self.model, self.forward, 'left', [0, 0, 0], relative=True, orientation_rpy_rad=bad)
            self.assertEqual(raised.exception.code, 'invalid_arm_target')

    def test_speed_is_the_hands_speed_and_is_bounded(self):
        target = [0.3, 0.3, 0.2]
        default = plan_arm_move(self.model, self.forward, 'left', target)
        # A ceiling: the joint speed limit usually keeps the hand slower than this.
        self.assertLessEqual(default['speed_m_s'], DEFAULT_SPEED_M_S + 1e-3)
        self.assertGreater(default['speed_m_s'], 0.04)
        slow = plan_arm_move(self.model, self.forward, 'left', target, speed_m_s=0.05)
        self.assertAlmostEqual(slow['speed_m_s'], 0.05, places=2)
        self.assertGreater(slow['duration_s'], 2 * default['duration_s'])
        self.assertEqual(slow['points'], default['points'], 'speed changes the timing, not the path')
        fast = plan_arm_move(self.model, self.forward, 'left', target, speed_m_s=5.0)
        self.assertIn('speed_limited', fast['warnings'])
        self.assertLessEqual(fast['speed_m_s'], MAX_SPEED_M_S + 1e-3)
        for bad in (0, -0.1, float('nan'), float('inf')):
            with self.subTest(speed=bad), self.assertRaises(ArmPlanError) as raised:
                plan_arm_move(self.model, self.forward, 'left', target, speed_m_s=bad)
            self.assertEqual(raised.exception.code, 'invalid_arm_speed')

    def test_out_of_reach_reports_the_farthest_point_on_the_line(self):
        start = self.model.tool_position(self.forward, 'left')
        target = np.array([0.6, 0.5, 0.5])
        with self.assertRaises(ArmPlanError) as raised:
            plan_arm_move(self.model, self.forward, 'left', target)
        error = raised.exception
        self.assertEqual(error.code, 'target_unreachable')
        nearest = np.array(error.facts['nearest_reachable'])
        self.assertLess(line_distance(nearest, start, target), 0.002)
        self.assertLess(float(np.linalg.norm(target - nearest)), float(np.linalg.norm(target - start)) - 0.05)
        # What the refusal names as reachable is reachable.
        plan = plan_arm_move(self.model, self.forward, 'left', nearest)
        np.testing.assert_allclose(self.model.tool_position(np.array(plan['q_end']), 'left'), nearest,
                                   atol=POSITION_TOLERANCE_M)

    def test_a_target_inside_the_body_is_refused_with_the_volume_named(self):
        for target, volumes in (([0.12, 0.0, 0.25], {'torso', 'chest_devices'}),   # on the chest
                                ([0.05, 0.05, 0.50], {'head', 'torso', 'chest_devices'}),
                                ([0.10, 0.0, -0.20], {'lower_body', 'torso'})):      # between the legs
            with self.subTest(target=target), self.assertRaises(ArmPlanError) as raised:
                plan_arm_move(self.model, self.forward, 'left', target)
            self.assertEqual(raised.exception.code, 'path_through_body')
            self.assertIn(raised.exception.facts['blocking'], volumes)
            self.assertEqual(len(raised.exception.facts['nearest_reachable']), 3)

    def test_the_two_hands_are_kept_apart(self):
        # The right hand waits in front of the body; the left hand is sent onto it.
        right_out = plan_arm_move(self.model, self.forward, 'right', [0.33, -0.08, 0.15])
        with self.assertRaises(ArmPlanError) as raised:
            plan_arm_move(self.model, right_out['q_end'], 'left', [0.33, -0.02, 0.15])
        self.assertEqual(raised.exception.code, 'path_through_body')
        self.assertIn(raised.exception.facts['blocking'], {'other_arm', 'chest_devices', 'torso'})

    def test_a_line_blocked_by_the_body_goes_through_the_ready_point(self):
        target = np.array([0.30, 0.10, 0.40])
        plan = plan_arm_move(self.model, self.hanging, 'left', target)
        ready = ready_point(self.model, self.hanging, 'left')
        np.testing.assert_allclose(plan['via'], ready, atol=6e-4)
        points = full(plan)
        hands = [self.model.tool_position(q, 'left') for q in points]
        self.assertLess(min(float(np.linalg.norm(hand - ready)) for hand in hands), 0.003,
                        'the hand did not pass the ready point')
        start = self.model.tool_position(self.hanging, 'left')
        for hand in hands:
            self.assertLess(min(line_distance(hand, start, ready), line_distance(hand, ready, target)), 0.003)
        np.testing.assert_allclose(hands[-1], target, atol=POSITION_TOLERANCE_M)
        self.assertGreater(plan['path_m'], plan['distance_m'])
        self.assertEqual(check_path(self.model, self.hanging, points), (None, None))
        self.assertLessEqual(len(points), self.model.data['limits']['max_points'])
        # From the ready point itself the same target needs no detour.
        direct = plan_arm_move(self.model, self.forward, 'left', target)
        self.assertNotIn('via', direct)

    def test_ready_point_turns_with_the_waist(self):
        turned = self.hanging.copy()
        turned[0] = 0.5
        a, b = ready_point(self.model, self.hanging, 'left'), ready_point(self.model, turned, 'left')
        np.testing.assert_allclose([b[0], b[1]], [a[0] * math.cos(.5) - a[1] * math.sin(.5),
                                                  a[0] * math.sin(.5) + a[1] * math.cos(.5)], atol=5e-3)
        left, right = ready_point(self.model, self.hanging, 'left'), ready_point(self.model, self.hanging, 'right')
        np.testing.assert_allclose(left * [1, -1, 1], right, atol=1e-9)
        # The waist is held: a plan with the waist turned still reaches its target.
        plan = plan_arm_move(self.model, turned, 'left', b + [0.05, 0.05, 0.1])
        self.assertEqual(plan['q_start'][0], 0.5)
        np.testing.assert_allclose(self.model.tool_position(np.array(plan['q_end']), 'left'),
                                   b + [0.05, 0.05, 0.1], atol=POSITION_TOLERANCE_M)

    def test_an_arm_that_starts_inside_a_volume_may_only_move_out(self):
        # Left hand pressed against the front of the pelvis: inside two volumes at once,
        # as an arm can be after a push or when the estimated volumes are too generous.
        inside = pose(self.model, left_shoulder_roll=-0.25, left_shoulder_yaw=-0.5, left_elbow=1.1)
        before = self.model.clearances(inside)
        self.assertLess(before['lower_body'], -0.005)
        self.assertLess(before['torso'], -0.005)
        hand = self.model.tool_position(inside, 'left')
        out = plan_arm_move(self.model, inside, 'left', hand + [0.10, 0.12, 0.05])
        self.assertNotIn('via', out)
        self.assertGreaterEqual(min(self.model.clearances(np.array(out['q_end'])).values()), 0.0)
        for deeper in ([-0.03, -0.03, 0.0], [0.0, -0.04, 0.0]):
            with self.subTest(offset=deeper), self.assertRaises(ArmPlanError) as raised:
                plan_arm_move(self.model, inside, 'left', hand + deeper)
            self.assertEqual(raised.exception.code, 'path_through_body')
            self.assertIn(raised.exception.facts['blocking'], {'lower_body', 'torso'})
        # Once out, the way back in is closed.
        with self.assertRaises(ArmPlanError) as raised:
            plan_arm_move(self.model, out['q_end'], 'left', hand)
        self.assertEqual(raised.exception.code, 'path_through_body')

    def test_small_and_malformed_requests_are_refused(self):
        hand = self.model.tool_position(self.forward, 'left')
        cases = [(dict(side='left', target=hand + [0.001, 0, 0]), 'empty_arm_move'),
                 (dict(side='left', target=[0, 0, 0.002], relative=True), 'empty_arm_move'),
                 (dict(side='both', target=[0.3, 0.2, 0.2]), 'invalid_arm_side'),
                 (dict(side='left', target=[0.3, 0.2]), 'invalid_arm_target'),
                 (dict(side='left', target=[0.3, 0.2, float('nan')]), 'invalid_arm_target'),
                 (dict(side='left', target=['a', 0, 0]), 'invalid_arm_target'),
                 (dict(side='left', target=[3.0, 0.0, 0.0]), 'invalid_arm_target')]
        for arguments, code in cases:
            with self.subTest(code=code, arguments=str(arguments)[:60]), self.assertRaises(ArmPlanError) as raised:
                plan_arm_move(self.model, self.forward, **arguments)
            self.assertEqual(raised.exception.code, code)
        for bad in (np.zeros(16), np.full(JOINTS, float('nan'))):
            with self.assertRaises(ArmPlanError) as raised:
                plan_arm_move(self.model, bad, 'left', [0.3, 0.2, 0.2])
            self.assertEqual(raised.exception.code, 'arm_state_invalid')

    def test_right_arm_plans_mirror_left_arm_plans(self):
        left = plan_arm_move(self.model, self.forward, 'left', [0.33, 0.22, 0.25])
        right = plan_arm_move(self.model, self.forward, 'right', [0.33, -0.22, 0.25])
        self.assertEqual(len(left['points']), len(right['points']))
        for a, b in zip(left['points'], right['points']):
            np.testing.assert_allclose(np.array(a[:ARM]) * MIRROR, b[ARM:], atol=2e-3)
        self.assertAlmostEqual(left['duration_s'], right['duration_s'], places=1)

    def test_the_end_effector_profile_sets_which_point_reaches_the_target(self):
        dex3 = ArmModel.load('dex3')
        target = [0.33, 0.2, 0.2]
        plan = plan_arm_move(dex3, self.forward, 'left', target)
        end = np.array(plan['q_end'])
        np.testing.assert_allclose(dex3.tool_position(end, 'left'), target, atol=POSITION_TOLERANCE_M)
        self.assertGreater(float(np.linalg.norm(self.model.tool_position(end, 'left') - target)), 0.003)

    def test_the_wrist_stays_quiet_and_plans_are_repeatable(self):
        plan = plan_arm_move(self.model, self.hanging, 'left', [0.3, 0.25, 0.15])
        end = np.array(plan['q_end'])[self.model.arm_slice('left')]
        start = self.hanging[self.model.arm_slice('left')]
        self.assertLess(float(np.max(np.abs(end[4:] - start[4:]))), 0.35, 'the wrist did most of the reaching')
        self.assertGreater(float(np.max(np.abs(end[:4] - start[:4]))), 0.3)
        self.assertEqual(plan, plan_arm_move(self.model, self.hanging, 'left', [0.3, 0.25, 0.15]))
        np.testing.assert_allclose(rest_posture('right'), rest_posture('left') * MIRROR)

    def test_inverse_kinematics_reaches_nearby_points_from_random_configurations(self):
        rng = np.random.default_rng(5)
        solved = 0
        for _ in range(60):
            side = 'left' if rng.random() < .5 else 'right'
            index = self.model.arm_slice(side)
            low, high = self.model.arm_limits(side)
            q = np.zeros(JOINTS)
            q[index] = rng.uniform(low + 0.3, high - 0.3)
            nearby = q.copy()
            nearby[index] = np.clip(q[index] + rng.uniform(-0.15, 0.15, ARM), low, high)
            target = self.model.tool_position(nearby, side)
            result, reached = solve_position(self.model, q, side, target)
            self.assertTrue(self.model.within_limits(result))
            if reached:
                solved += 1
                self.assertLessEqual(float(np.linalg.norm(self.model.tool_position(result, side) - target)),
                                     POSITION_TOLERANCE_M)
        self.assertGreaterEqual(solved, 57, 'inverse kinematics failed on reachable nearby points')

    def test_check_path_is_the_planners_own_test(self):
        clear = pose(self.model, left_shoulder_pitch=-0.6, left_elbow=0.4)
        into_chest = pose(self.model, left_shoulder_yaw=-1.3, left_elbow=-0.6)
        self.assertEqual(check_path(self.model, self.forward, [clear]), (None, None))
        index, blocking = check_path(self.model, self.forward, [clear, into_chest, clear])
        self.assertEqual(index, 1)
        self.assertIn(blocking, {'torso', 'chest_devices'})
        # Both ends clear but the joint-linear path between them is not: caught by sampling.
        mirrored_out = pose(self.model, left_shoulder_yaw=-1.3, left_shoulder_roll=0.9, left_elbow=0.3)
        self.assertGreaterEqual(min(self.model.clearances(mirrored_out).values()), 0.0)
        across = pose(self.model, left_shoulder_yaw=-1.3, left_shoulder_roll=-0.9, left_shoulder_pitch=-1.0,
                      left_elbow=-0.9)
        if min(self.model.clearances(across).values()) >= 0.0:
            index, _ = check_path(self.model, mirrored_out, [across])
            self.assertEqual(index, 0)

    def test_legacy_dfq_changes_ik_branch_when_both_cartesian_fast_paths_are_blocked(self):
        model, start = self.legacy_dfq, self.dfq_start
        hand = model.tool_position(start, 'left')
        goal = hand + [0.1, 0.0, 0.2]
        for wanted in (goal, ready_point(model, start, 'left')):
            with self.assertRaises(ArmPlanError):
                arm_plan._line(model, start, 'left', hand, wanted, DEFAULT_SPEED_M_S,
                               arm_plan.PathClearance(arm_plan._moving_clearances(model, start, 'left')), 60)
        plan = plan_arm_move(model, start, 'left', [0.1, 0.0, 0.2], relative=True)
        self.assertTrue(plan['detour'])
        self.assertEqual(plan['detour_kind'], 'joint_space')
        self.assertGreater(plan['path_m'], plan['distance_m'] + 0.01)
        self.assertGreater(float(np.max(np.abs(np.array(plan['q_end']) - start))), 0.5)
        self.assertGreaterEqual(min(arm_plan._moving_clearances(model, np.array(plan['q_end']), 'left').values()), 0.0)
        # The opposite arm's existing model overlap remains; it cannot conceal
        # collision at the commanded arm's endpoint or be moved out of the way.
        self.assertLess(model.clearances(np.array(plan['q_end']))['lower_body'], 0.0)
        np.testing.assert_allclose(model.tool_position(np.array(plan['q_end']), 'left'), goal,
                                   atol=POSITION_TOLERANCE_M)
        self.assertEqual(check_path(model, start, full(plan)), (None, None))
        for point in full(plan):
            np.testing.assert_array_equal(point[:WAIST], start[:WAIST])
            np.testing.assert_array_equal(point[model.arm_slice('right')], start[model.arm_slice('right')])
        self.assertEqual(plan, plan_arm_move(model, start, 'left', [0.1, 0.0, 0.2], relative=True))

    def test_dfq_detour_reports_actual_curve_length_and_obeys_speed_between_waypoints(self):
        model, start = self.legacy_dfq, self.dfq_start
        normal = plan_arm_move(model, start, 'left', [0.1, 0.0, 0.2], relative=True)
        slow = plan_arm_move(model, start, 'left', [0.1, 0.0, 0.2], relative=True, speed_m_s=0.03)
        self.assertEqual(normal['points'], slow['points'])
        self.assertGreater(slow['duration_s'], normal['duration_s'])
        self.assertLessEqual(slow['speed_m_s'], 0.03)
        previous, measured_length = start, 0.0
        for point, seconds in zip(full(slow), slow['dt']):
            delta = point - previous
            for fraction in np.linspace(0.0, 1.0, 31):
                q = previous + fraction * delta
                velocity = model.jacobian(q, 'left') @ (delta[model.arm_slice('left')] / seconds)
                self.assertLessEqual(float(np.linalg.norm(velocity)), 0.03 + 1e-9)
            self.assertLessEqual(float(np.max(np.abs(delta))) / seconds,
                                 model.data['limits']['max_joint_speed_rad_s'] * JOINT_SPEED_SHARE + 1e-9)
            before = model.tool_position(previous, 'left')
            for q in interpolate(previous, point, 0.005):
                after = model.tool_position(q, 'left')
                measured_length += float(np.linalg.norm(after - before))
                before = after
            previous = point
        self.assertAlmostEqual(slow['path_m'], measured_length, delta=0.0006)
        self.assertAlmostEqual(slow['speed_m_s'], measured_length / sum(slow['dt']), delta=0.0006)
        self.assertAlmostEqual(slow['duration_s'], sum(slow['dt']), delta=0.0006)

    def test_dfq_colliding_endpoint_is_refused_even_with_an_existing_opposite_arm_overlap(self):
        # This palm point lies inside the lower-body volume expanded by the
        # unchanged DFQ radius, regardless of which IK wrist posture is chosen.
        with self.assertRaises(ArmPlanError) as raised:
            plan_arm_move(self.legacy_dfq, self.dfq_start, 'left', [0.03, 0.23, -0.15])
        self.assertEqual(raised.exception.code, 'path_through_body')
        self.assertIn(raised.exception.facts['blocking'], {'lower_body', 'torso'})
        self.assertTrue(raised.exception.facts['endpoint_collision'])

    def test_dfq_detour_mirrors_and_keeps_a_small_outlet_point_budget(self):
        model = self.legacy_dfq
        left = plan_arm_move(model, self.dfq_start, 'left', [0.1, 0, 0.2], relative=True)
        mirrored = self.dfq_start.copy()
        mirrored[:WAIST] *= [-1, -1, 1]
        mirrored[self.dfq.arm_slice('left')] = self.dfq_start[self.dfq.arm_slice('right')] * MIRROR
        mirrored[self.dfq.arm_slice('right')] = self.dfq_start[self.dfq.arm_slice('left')] * MIRROR
        right = plan_arm_move(model, mirrored, 'right', [0.1, 0, 0.2], relative=True)
        self.assertTrue(right['detour'])
        self.assertEqual(len(left['points']), len(right['points']))
        for a, b in zip(left['points'], right['points']):
            np.testing.assert_allclose(np.array(a[:ARM]) * MIRROR, np.array(b[ARM:]), atol=0.002)
        data = dict(model.data)
        data['limits'] = {**data['limits'], 'max_points': 3}
        small = ArmModel(data, 'inspire_dfq')
        plan = plan_arm_move(small, self.dfq_start, 'left', [0.1, 0, 0.2], relative=True)
        self.assertLessEqual(len(plan['points']), 3)
        self.assertEqual(check_path(small, self.dfq_start, full(plan)), (None, None))
        self.assertTrue(all(small.within_limits(q) for q in full(plan)))

    def test_dfq_link_geometry_accepts_the_requested_direct_motion_and_checks_every_segment(self):
        latest = np.array([.012146,-.036253,-.087215,.254749,.184030,-.015520,1.203851,
                           -.044605,.000731,.102897,.232374,-.164723,.029170,1.252040,
                           .076495,.015376,-.126889])
        for start in (self.dfq_start, latest):
            with self.subTest(start=start.tolist()):
                plan = plan_arm_move(self.dfq, start, 'left', [.1, 0., .2], relative=True, speed_m_s=.02)
                self.assertFalse(plan.get('detour', False))
                np.testing.assert_allclose(self.dfq.tool_position(plan['q_end'], 'left'),
                                           self.dfq.tool_position(start, 'left') + [.1, 0., .2],
                                           atol=POSITION_TOLERANCE_M)
                self.assertEqual(check_path(self.dfq, start, full(plan)), (None, None))
                self.assertGreaterEqual(min(self.dfq.clearances(plan['q_end'], 'left').values()), 0.)
                for point in full(plan):
                    np.testing.assert_array_equal(point[:WAIST], start[:WAIST])
                    np.testing.assert_array_equal(point[self.dfq.arm_slice('right')], start[self.dfq.arm_slice('right')])
        into_chest = pose(self.dfq, left_shoulder_yaw=-1.3, left_elbow=-.6)
        self.assertIsNotNone(check_path(self.dfq, np.zeros(JOINTS), [into_chest])[1])

    def test_requested_dfq_motion_fits_five_seconds_without_raising_joint_limits(self):
        start = np.array([.012334,-.030821,-.089831,.257613,.192059,.025203,1.204475,
                          -.045049,.001019,.101015,.23543,-.154932,.02132,1.25228,
                          .077214,.014429,-.126793])
        slow = plan_arm_move(self.dfq, start, 'left', [.1, 0, .2], relative=True, speed_m_s=.02)
        faster = plan_arm_move(self.dfq, start, 'left', [.1, 0, .2], relative=True, speed_m_s=.08)
        self.assertGreater(slow['duration_s'], 10.)
        self.assertLess(faster['duration_s'], 5.)
        self.assertEqual(slow['points'], faster['points'])
        self.assertEqual(check_path(self.dfq, start, full(faster)), (None, None))
        previous = start
        for point, seconds in zip(full(faster), faster['dt']):
            velocity = (point - previous) / seconds
            self.assertLessEqual(float(np.max(np.abs(velocity))),
                                 self.dfq.data['limits']['max_joint_speed_rad_s'] * JOINT_SPEED_SHARE + 1e-9)
            for fraction in np.linspace(0., 1., 11):
                q = previous + fraction * (point - previous)
                tip_speed = np.linalg.norm(self.dfq.jacobian(q, 'left') @ velocity[self.dfq.arm_slice('left')])
                self.assertLessEqual(float(tip_speed), .08 + 1e-9)
            previous = point

    def test_joint_tree_routes_around_an_obstacle_and_shortcuts_keep_the_history(self):
        # A planar configuration obstacle isolates the tree algorithm from IK.
        # The direct edge intersects a radius-.5 forbidden disk; the side
        # postures must produce a real bend, including after shortcutting.
        start = np.zeros(JOINTS)
        start[WAIST] = -1.0
        end = start.copy()
        end[WAIST] = 1.0
        def gaps(model, q, side):
            return {'torso': float(np.hypot(q[WAIST], q[WAIST + 1])) - 0.5}
        with patch.object(arm_plan, 'solve_position', return_value=(end, True)), \
                patch.object(arm_plan, '_moving_clearances', side_effect=gaps):
            path, reached, _ = arm_plan._joint_detour(self.model, start, 'left', np.zeros(3))
            self.assertTrue(reached)
            self.assertIsNotNone(path)
            self.assertGreater(len(path), 1, 'a direct edge would pass through the obstacle')
            self.assertTrue(arm_plan._SearchChecks(self.model, 'left').path(start, path))
            previous = start
            for point in path:
                for q in interpolate(previous, point, 0.005):
                    self.assertGreaterEqual(gaps(self.model, q, 'left')['torso'], -1e-9)
                    np.testing.assert_array_equal(q[:WAIST], start[:WAIST])
                    np.testing.assert_array_equal(q[WAIST + ARM:], start[WAIST + ARM:])
                previous = point

    def test_joint_tree_has_a_fixed_collision_query_budget(self):
        start = np.zeros(JOINTS)
        start[WAIST] = -1.0
        end = start.copy()
        end[WAIST] = 1.0
        # An infinite separating wall cannot be circumvented by more samples.
        def gaps(model, q, side):
            return {'torso': abs(float(q[WAIST])) - 0.4}
        with patch.object(arm_plan, 'solve_position', return_value=(end, True)), \
                patch.object(arm_plan, '_moving_clearances', side_effect=gaps) as calls, \
                patch.object(arm_plan, '_CLEARANCE_BUDGET', 80):
            path, reached, _ = arm_plan._joint_detour(self.model, start, 'left', np.zeros(3))
            self.assertIsNone(path)
            self.assertTrue(reached)
            self.assertLessEqual(calls.call_count, 80 + arm_plan._IK_SEEDS + 1)

    def test_cartesian_fast_paths_do_not_spend_the_detour_search_budget(self):
        with patch.object(arm_plan, '_joint_detour', side_effect=AssertionError('unexpected tree search')):
            direct = plan_arm_move(self.model, self.forward, 'left', [0.35, 0.2, 0.3])
            ready = plan_arm_move(self.model, self.hanging, 'left', [0.30, 0.10, 0.40])
        self.assertEqual(direct['detour_kind'], 'none')
        self.assertEqual(ready['detour_kind'], 'ready')

    def test_unreachable_ik_search_exhausts_its_finite_seed_list(self):
        with patch.object(arm_plan, 'solve_position', return_value=(self.forward, False)) as solve:
            path, reached, blocking = arm_plan._joint_detour(self.model, self.forward, 'left', np.zeros(3))
        self.assertIsNone(path)
        self.assertFalse(reached)
        self.assertIsNone(blocking)
        self.assertEqual(solve.call_count, arm_plan._IK_SEEDS)

    def test_goal_collection_and_failed_tree_expansion_have_separate_bounds(self):
        # Every IK solve yields a distinct valid goal. The edge checker rejects
        # every connection, so neither a goal nor a new tree node can finish it.
        goals = []
        for number in range(arm_plan._MAX_GOALS):
            q = self.forward.copy()
            q[WAIST] = .1 + .07 * number
            self.assertTrue(self.model.within_limits(q))
            goals.append(q)
        iterations = 9
        with patch.object(arm_plan, 'solve_position', side_effect=[(q, True) for q in goals]) as solve, \
                patch.object(arm_plan, '_endpoint_blocking', return_value=None), \
                patch.object(arm_plan, '_moving_clearances', return_value={'torso': 1.0}), \
                patch.object(arm_plan._SearchChecks, 'edge', return_value=None) as edges, \
                patch.object(arm_plan, '_SEARCH_ITERATIONS', iterations):
            path, reached, _ = arm_plan._joint_detour(self.model, self.forward, 'left', np.zeros(3))
        self.assertIsNone(path)
        self.assertTrue(reached)
        self.assertEqual(solve.call_count, arm_plan._MAX_GOALS)
        self.assertEqual(edges.call_count, arm_plan._MAX_GOALS + iterations)

    def test_tree_stops_at_its_node_bound_even_with_unused_iterations(self):
        # Partial expansions always succeed, while the final connection is
        # blocked. This consumes nodes without exhausting collision queries.
        start = self.forward.copy()
        start[WAIST] = -1.0
        goal = start.copy()
        goal[WAIST] = 1.0
        accepted = []
        def edge(previous, point, history):
            if np.array_equal(point, goal):
                return None
            accepted.append(point.copy())
            return history
        nodes = 8
        with patch.object(arm_plan, 'solve_position', return_value=(goal, True)), \
                patch.object(arm_plan, '_endpoint_blocking', return_value=None), \
                patch.object(arm_plan, '_moving_clearances', return_value={'torso': 1.0}), \
                patch.object(arm_plan._SearchChecks, 'edge', side_effect=edge), \
                patch.object(arm_plan, '_MAX_NODES', nodes), \
                patch.object(arm_plan, '_SEARCH_ITERATIONS', 100):
            path, reached, _ = arm_plan._joint_detour(self.model, start, 'left', np.zeros(3))
        self.assertIsNone(path)
        self.assertTrue(reached)
        self.assertEqual(len(accepted), nodes - 1)

    def test_detour_edges_preserve_the_initial_overlap_escape_history(self):
        start = np.zeros(JOINTS)
        def gaps(model, q, side):
            return {'torso': float(q[WAIST]) - 0.10}
        improved = start.copy()
        improved[WAIST] = 0.06
        deeper_again = start.copy()
        deeper_again[WAIST] = 0.03
        escaped = start.copy()
        escaped[WAIST] = 0.12
        with patch.object(arm_plan, '_moving_clearances', side_effect=gaps):
            checks = arm_plan._SearchChecks(self.model, 'left')
            history = arm_plan.PathClearance(gaps(self.model, start, 'left'))
            after = checks.edge(start, improved, history)
            self.assertIsNotNone(after)
            self.assertIsNone(checks.edge(improved, deeper_again, after))
            self.assertTrue(checks.path(start, [improved, escaped]))
            self.assertFalse(checks.path(start, [improved, deeper_again, escaped]))
            self.assertFalse(checks.path(start, [escaped, improved]))


if __name__ == '__main__':
    unittest.main()
