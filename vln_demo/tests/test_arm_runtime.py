"""robot_arm_move / robot_arm_release end to end: runtime -> bridge client -> the arm outlet's
real core with simulated joints. No DDS, no robot."""
import asyncio
import copy
import json
import time
import unittest

import numpy as np

from agent_harness import ros_sensor_bridge as bridge
from agent_harness.arm_kinematics import ArmModel, rpy_matrix
from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import catalogue
from agent_harness.model_projection import compact_codex_result
from test_arm_control import Simulator, simulator_binary
from test_codex_runtime import Backend


class ArmBackend(Backend):
    """The shared fake bridge, with arm operations served by a real arm outlet client."""

    def __init__(self, arm_client=None):
        super().__init__()
        self.arm_client = arm_client
        self.state['control'] = {'available': True, 'controller': 'official',
                                 'official': {'walking': True, 'fsm_id': 500, 'fsm_mode': 0}}

    def request(self, payload, timeout_ms=0):
        if isinstance(payload, dict) and str(payload.get('op', '')).startswith('arm_'):
            self.calls.append(copy.deepcopy(payload))
            if self.arm_client is None:
                return {'ok': False, 'accepted': False, 'error': 'arm_outlet_unavailable', 'dispatched': False}
            return self.arm_client.request(payload)
        return super().request(payload, timeout_ms)

    def arm_ops(self):
        return [call['op'] for call in self.calls if isinstance(call, dict) and str(call.get('op', '')).startswith('arm_')]


def move(request_id, side='left', x=0.33, y=0.22, z=0.25, **extra):
    return {'request_id': request_id, 'reason': 'test', 'side': side, 'x': x, 'y': y, 'z': z, **extra}


async def lower_both(runtime, sim, prefix='lower'):
    for side, sign in (('left', 1), ('right', -1)):
        result = await runtime.arm_move(move(prefix + side, side=side, x=.04, y=sign * .25, z=-.12))
        if not result.get('accepted'):
            raise AssertionError(result)
        await asyncio.to_thread(sim.wait, lambda arm: arm['state'] == 'holding', 12)


class ArmToolCatalogueTests(unittest.IsolatedAsyncioTestCase):
    async def test_stationary_arm_summary_keeps_walking_unavailable(self):
        from unittest.mock import patch
        backend = ArmBackend()
        runtime = RobotRuntime(request=backend.request, controller='official')
        try:
            raw = {'state': 'released', 'engaged': False, 'end_effector': 'rubber_hand',
                   'controller': {'state': 'arms_only', 'walking': False, 'arm_sdk_available': True,
                                  'admission_mode': 'integration', 'motion_validated': False,
                                  'motion_range': 'model_joint_limits', 'collision_policy': 'planned_only',
                                  'measured_collision_check_enabled': False}}
            with patch.object(runtime, 'load_arm_model', side_effect=ValueError('no joints')):
                result = runtime.arm_summary(raw)
                self.assertTrue(result['arm_sdk_available'])
                self.assertFalse(result['controller_walking'])
                self.assertEqual(result['scope'], 'stationary')
                self.assertEqual(result['admission_mode'], 'integration')
                self.assertFalse(result['motion_validated'])
                self.assertEqual(result['motion_range'], 'model_joint_limits')
                self.assertEqual(result['collision_policy'], 'planned_only')
                self.assertFalse(result['measured_collision_check_enabled'])
                raw['controller']['arm_sdk_available'] = False
                self.assertFalse(runtime.arm_summary(raw)['arm_sdk_available'])
        finally:
            await runtime.close()

    def test_arm_tools_exist_only_under_the_official_controller(self):
        custom, official = catalogue('pocket4', 'custom')[1], catalogue('pocket4', 'official')[1]
        arm_tools = {'robot_arm_move', 'robot_arm_step', 'robot_arm_release'}
        self.assertEqual(set(official) - set(custom), arm_tools)
        self.assertFalse(arm_tools & set(custom))
        schema = official['robot_arm_move']['inputSchema']
        self.assertEqual(schema['required'], ['request_id', 'reason', 'side', 'x', 'y', 'z'])
        self.assertEqual(schema['properties']['side']['enum'], ['left', 'right'])
        from agent_harness import arm_plan, codex_tools
        self.assertEqual(schema['properties']['speed_m_s']['maximum'], arm_plan.MAX_SPEED_M_S)
        self.assertEqual((codex_tools.ARM_DEFAULT_SPEED_M_S, codex_tools.ARM_MAX_SPEED_M_S),
                         (arm_plan.DEFAULT_SPEED_M_S, arm_plan.MAX_SPEED_M_S))
        self.assertIn('省略时 0.15', schema['properties']['speed_m_s']['description'])
        # Claude Code drops a tool whose schema has a top-level anyOf / oneOf.
        for name in arm_tools:
            self.assertFalse({'anyOf', 'oneOf', 'allOf'} & set(official[name]['inputSchema']), name)
            self.assertFalse(official[name]['read_only'])

    async def test_custom_controller_connection_has_no_arm_tools_and_reads_no_arm_state(self):
        backend = ArmBackend()
        runtime = RobotRuntime(request=backend.request, controller='custom')
        result, _ = await runtime.call('robot_arm_move', move('a'))
        self.assertFalse(result['ok'])
        self.assertEqual(result['error'], 'unknown_tool')
        status, _ = await runtime.call('robot_status', {})
        self.assertNotIn('arm', status)
        self.assertEqual(backend.arm_ops(), [])
        await runtime.close()
        self.assertEqual(backend.arm_ops(), [], 'a session that never had arm tools touched the arm outlet')

    async def test_without_an_arm_outlet_the_tools_say_so_and_nothing_else_breaks(self):
        backend = ArmBackend()
        runtime = RobotRuntime(request=backend.request, controller='official')
        status, _ = await runtime.call('robot_status', {})
        self.assertTrue(status['ok'], 'a missing arm outlet must not fail the walking status')
        self.assertEqual(status['arm'], {'engaged': False, 'state': 'unavailable', 'reason': 'arm_outlet_unavailable'})
        result = await runtime.arm_move(move('a'))
        self.assertEqual((result['error'], result['dispatched']), ('arm_unavailable', False))
        self.assertEqual(runtime.records, {})
        released = await runtime.arm_release({'request_id': 'r', 'reason': 'done'})
        self.assertFalse(released['ok'] or released['released'])
        self.assertEqual(released['error'], 'arm_outlet_unavailable')
        self.assertNotIn('arm_release', backend.arm_ops())


    async def test_schema_rejects_malformed_arm_requests_before_any_bridge_call(self):
        backend = ArmBackend()
        runtime = RobotRuntime(request=backend.request, controller='official')
        for bad in (move('a', side='both'), move('a', x=5.0), move('a', speed_m_s=0), move('a', speed_m_s=1.0),
                    {k: v for k, v in move('a').items() if k != 'z'}, move('a', extra_field=1),
                    {k: v for k, v in move('a').items() if k != 'reason'}):
            result, _ = await runtime.call('robot_arm_move', bad)
            self.assertFalse(result['ok'], bad)
        self.assertEqual(backend.arm_ops(), [])

    async def test_lost_handback_receipt_blocks_until_a_fenced_release_is_observed(self):
        runtime = RobotRuntime(request=ArmBackend().request, controller='official')
        record = {'backend': 'arm', 'reservation_id': 'old-generation', 'receipt': {'arm_outcome_unknown': True}}
        runtime.records['release'] = record
        held = {'engaged': True, 'state': 'holding'}
        _, _, problem = await runtime.arm_replace_motion(held, 'new')
        self.assertEqual(problem['error'], 'previous_arm_operation_unconfirmed')
        released = {'engaged': False, 'state': 'released', 'handback_confirmed': True, 'weight': 0}
        self.assertIsNone((await runtime.arm_replace_motion(released, 'new'))[2])
        self.assertTrue(record['receipt']['arm_outcome_unknown'], 'do not invent an API receipt')
        self.assertIsNone((await runtime.arm_replace_motion(held, 'next'))[2])
        runtime.records['legacy'] = {'backend': 'arm', 'receipt': {'arm_outcome_unknown': True}}
        self.assertEqual((await runtime.arm_replace_motion(released, 'next'))[2]['previous_request_id'], 'legacy')


@unittest.skipUnless(simulator_binary(), 'needs g1_arm_outlet_sim built with navigation_bridge')
class ArmRuntimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.sim = Simulator(scale=20)
        self.addCleanup(self.sim.close)
        self.backend = ArmBackend(self.sim.client)
        self.runtime = RobotRuntime(request=self.backend.request, controller='official')
        self.model = ArmModel.load()

    def hand(self, side='left', commanded=True):
        arm = self.sim.state()
        return self.model.tool_position(np.array(arm['q_cmd' if commanded and 'q_cmd' in arm else 'q']), side)

    async def test_status_reports_who_holds_the_arms_and_where_the_hands_are(self):
        status, _ = await self.runtime.call('robot_status', {})
        arm = status['arm']
        self.assertEqual((arm['engaged'], arm['state'], arm['end_effector'], arm['frame']),
                         (False, 'released', 'rubber_hand', 'body'))
        np.testing.assert_allclose([arm['left'][k] for k in 'xyz'], self.hand('left', False), atol=6e-4)
        self.assertAlmostEqual(arm['left']['y'], -arm['right']['y'], places=2)
        self.assertNotIn('q', arm, 'raw joint vectors do not belong in the model-facing status')
        self.assertNotIn('q_cmd', arm, 'raw commanded joints do not belong in the model-facing status')
        self.assertLess(len(json.dumps(arm)), 560)
        # A healthy idle arm block must not make the status look like a failure to the compactor.
        self.assertTrue(status['ok'])
        self.assertEqual(compact_codex_result('robot_status', status)['arm'], arm)
        detailed, _ = await self.runtime.call('robot_status', {'sections': ['arm', 'sensors']})
        self.assertIn('arm', detailed)
        self.assertIn('sensors', detailed)
        self.assertNotIn('arm_joints', detailed)

    async def test_joint_angles_are_a_part_of_the_status_the_model_selects(self):
        status, _ = await self.runtime.call('robot_status', {'sections': ['arm_joints']})
        joints, arm = status['arm_joints'], self.sim.state()
        self.assertEqual(joints['unit'], 'rad')
        self.assertEqual([len(joints['measured'][part]) for part in ('waist', 'left', 'right')], [3, 7, 7])
        np.testing.assert_allclose(joints['measured']['waist'] + joints['measured']['left'] + joints['measured']['right'],
                                   arm['q'], atol=6e-4)
        np.testing.assert_allclose([joints['hands_measured']['left'][k] for k in 'xyz'], self.hand('left', False),
                                   atol=6e-4)
        self.assertNotIn('commanded', joints, 'nothing is commanded while the arms are released')
        shown = compact_codex_result('robot_status', status)
        self.assertEqual(shown['arm_joints'], joints)
        self.assertNotIn('arm', shown)
        self.assertNotIn('pose', shown['state'])
        self.assertLess(len(json.dumps(shown, separators=(',', ':'))), 700)

        await self.runtime.arm_move(move('m1'))
        self.sim.wait(lambda arm: arm['state'] == 'holding')
        held, _ = await self.runtime.call('robot_status', {'sections': ['arm', 'arm_joints']})
        joints, arm = held['arm_joints'], self.sim.state()
        np.testing.assert_allclose(joints['commanded']['left'], arm['q_cmd'][3:10], atol=6e-4)
        self.assertIn('tracking_error_rad', joints)
        np.testing.assert_allclose([joints['hands_measured']['left'][k] for k in 'xyz'], self.hand('left', False),
                                   atol=2e-3)
        self.assertEqual(set(compact_codex_result('robot_status', held)) & {'arm', 'arm_joints'}, {'arm', 'arm_joints'})

    async def test_rotation_only_move_uses_commanded_pose_and_measured_status(self):
        await self.runtime.arm_move(move('setup'))
        self.sim.wait(lambda arm: arm['state'] == 'holding')
        start = self.model.arm(self.sim.state()['q_cmd'], 'left')
        result = await self.runtime.arm_move(move('rotate', x=0, y=0, z=0, relative=True,
                                                  roll_deg=0, pitch_deg=0, yaw_deg=8))
        self.assertTrue(result['ok'], result)
        raw = self.sim.wait(lambda arm: arm['state'] == 'holding')
        hand = self.model.arm(raw['q'], 'left')
        np.testing.assert_allclose(hand['tool'], start['tool'], atol=0.004)
        wanted = rpy_matrix(np.deg2rad([0, 0, 8])) @ start['rotation']
        np.testing.assert_allclose(hand['rotation'], wanted, atol=0.03)
        held, _ = await self.runtime.call('robot_status', {'sections': ['arm', 'arm_joints']})
        pose = held['arm_joints']['hands_measured']['left']
        angles = [pose[key] for key in ('roll_deg', 'pitch_deg', 'yaw_deg')]
        np.testing.assert_allclose(rpy_matrix(np.deg2rad(angles)), hand['rotation'], atol=2e-5)

    async def test_move_is_dispatched_without_arrival_polling(self):
        result = await self.runtime.arm_move(move('m1'))
        self.assertEqual(result['status'], 'executing', result)
        self.assertNotIn('arm_query', self.backend.arm_ops())
        self.assertEqual(self.backend.arm_ops().count('arm_move'), 1)
        self.sim.wait(lambda arm: arm['state'] == 'holding')
        np.testing.assert_allclose(self.hand('left', False), [.33, .22, .25], atol=3e-3)

    async def test_relative_moves_step_from_the_commanded_position(self):
        await self.runtime.arm_move(move('m1', side='right', y=-.22))
        self.sim.wait(lambda arm: arm['state'] == 'holding')
        sent = await self.runtime.arm_move(move('m2', side='right', x=0, y=-.04, z=.06, relative=True))
        self.assertTrue(sent['ok'], sent)
        self.sim.wait(lambda arm: arm['state'] == 'holding')
        np.testing.assert_allclose(self.hand('right', False), [.33, -.26, .31], atol=4e-3)
        self.assertEqual(self.backend.arm_ops().count('arm_engage'), 1)

    async def test_replay_and_conflict_never_move_twice(self):
        await self.runtime.arm_move(move('m1'))
        self.assertTrue((await self.runtime.arm_move(move('m1')))['replayed'])
        conflict = await self.runtime.arm_move(move('m1', z=0.3))
        self.assertEqual(conflict['error'], 'request_id_conflict')
        self.assertEqual(self.backend.arm_ops().count('arm_move'), 1)

    async def test_unreachable_and_blocked_targets_are_refused_with_facts_and_nothing_is_sent(self):
        far = await self.runtime.arm_move(move('far', x=0.9, y=0.5, z=0.6))
        self.assertFalse(far['ok'])
        self.assertEqual((far['error'], far['dispatched'], far['side']), ('target_unreachable', False, 'left'))
        self.assertEqual(len(far['nearest_reachable']), 3)
        chest = await self.runtime.arm_move(move('chest', x=0.12, y=0.0, z=0.25))
        self.assertEqual(chest['error'], 'path_through_body')
        self.assertIn(chest['blocking'], {'torso', 'chest_devices'})
        self.assertEqual(self.backend.arm_ops().count('arm_move'), 0)
        self.assertNotIn('far', self.runtime.records, 'a refused plan must stay retryable under the same id')
        # The arms were taken to plan from a still pose and remain held, where they were.
        self.assertEqual(self.sim.state()['state'], 'holding')
        # The point the refusal names can be reached.
        x, y, z = far['nearest_reachable']
        ok = await self.runtime.arm_move(move('near', x=x, y=y, z=z))
        self.assertTrue(ok['accepted'], ok)

    async def test_robot_stop_stops_a_moving_arm_at_once_and_keeps_it_held(self):
        task = asyncio.create_task(self.runtime.arm_move(
            move('long', x=0.2, y=0.3, z=0.35, speed_m_s=0.03)))
        deadline = time.monotonic() + 5
        while self.sim.state().get('state') != 'moving' and time.monotonic() < deadline:
            await asyncio.sleep(0.02)
        self.assertEqual(self.sim.state()['state'], 'moving')
        started = time.monotonic()
        stopped = await self.runtime.arm_stop('user asked')
        self.assertLess(time.monotonic() - started, 0.5, 'robot_stop waited behind the moving arm')
        self.assertTrue(stopped['ok'], stopped)
        self.assertTrue(stopped['cancelled'])
        receipt = await task
        self.assertTrue(receipt['accepted'])
        held = self.sim.wait(lambda arm: arm['state'] == 'holding')
        self.assertEqual(held['weight'], 1.0)
        self.assertGreater(float(np.linalg.norm(self.hand('left') - np.array([0.2, 0.3, 0.35]))), 0.03)
        # The arms are still taken and usable.
        again = await self.runtime.arm_move(move('next', x=0.0, y=0.0, z=0.03, relative=True))
        self.assertTrue(again['accepted'], again)
        self.assertEqual(self.backend.arm_ops().count('arm_engage'), 1)

    async def test_stop_remains_responsive_during_path_search_and_fences_its_result(self):
        import threading
        from unittest.mock import patch
        from agent_harness.official_arm_ik import request_plan
        searching, finish = threading.Event(), threading.Event()
        def delayed_plan(*args, **kwargs):
            searching.set()
            if not finish.wait(3):
                raise AssertionError('test did not release path search')
            return request_plan(*args, **kwargs)
        arguments = move('searching', x=0, y=0.02, z=0, relative=True)
        with patch('agent_harness.official_arm_ik.request_plan', side_effect=delayed_plan):
            task = asyncio.create_task(self.runtime.arm_move(arguments))
            try:
                deadline = time.monotonic() + 3
                while not searching.is_set() and time.monotonic() < deadline:
                    await asyncio.sleep(0.01)
                self.assertTrue(searching.is_set(), 'path search never started')
                started = time.monotonic()
                stopped = await self.runtime.arm_stop('cancel path search')
                self.assertLess(time.monotonic() - started, 0.5)
                self.assertTrue(stopped['ok'], stopped)
            finally:
                finish.set()
            result = await task
        self.assertEqual(result['status'], 'cancelled')
        self.assertFalse(result['dispatched'])
        self.assertEqual(self.backend.arm_ops().count('arm_move'), 0)
        replayed = await self.runtime.arm_move(arguments)
        self.assertEqual(replayed['status'], 'cancelled')
        self.assertEqual(self.backend.arm_ops().count('arm_move'), 0)

    async def test_stop_during_engage_hands_back_a_late_acknowledgement(self):
        from unittest.mock import patch
        acknowledged, deliver = asyncio.Event(), asyncio.Event()
        original_rpc = self.runtime.rpc
        async def delayed_engage(payload, *args, **kwargs):
            reply = await original_rpc(payload, *args, **kwargs)
            if payload.get('op') == 'arm_engage':
                acknowledged.set()
                await deliver.wait()
                reply = {**reply, 'arm_lease_id': 'late-engage-generation'}
            return reply
        with patch.object(self.runtime, 'rpc', side_effect=delayed_engage):
            task = asyncio.create_task(self.runtime.arm_move(move('late_engage')))
            try:
                await asyncio.wait_for(acknowledged.wait(), timeout=3)
                stopped = await self.runtime.arm_stop('stop while engaging')
                self.assertTrue(stopped['ok'], stopped)
            finally:
                deliver.set()
            result = await task
        self.assertEqual(result['status'], 'cancelled')
        self.assertTrue(result['handback']['accepted'])
        self.assertEqual(self.backend.arm_ops().count('arm_move'), 0)
        releases = [item for item in self.backend.calls if isinstance(item, dict) and item.get('op') == 'arm_release']
        self.assertEqual([item.get('reservation_id') for item in releases], ['late-engage-generation'])
        self.sim.wait(lambda arm: arm['state'] == 'released')

    async def test_new_request_replaces_a_waiting_move_from_the_measured_pose(self):
        original = self.backend.request
        stopped_pose = []

        def measured_offset(payload, timeout_ms=0):
            reply = original(payload, timeout_ms)
            if isinstance(payload, dict) and payload.get('op') == 'arm_state':
                arm = reply.get('arm', {})
                if arm.get('state') == 'holding' and (arm.get('trajectory') or {}).get('reason') == 'superseded':
                    # Simulate a stationary arm whose joint angles differ from its last command.
                    arm['q'][6] += 0.06
                    stopped_pose.append(self.model.tool_position(np.array(arm['q']), 'left'))
            return reply

        self.runtime.request = measured_offset
        first = move('first', x=.2, y=.3, z=.35, speed_m_s=.01)
        task = asyncio.create_task(self.runtime.arm_move(first))
        deadline = time.monotonic() + 5
        while self.sim.state()['state'] != 'moving' and time.monotonic() < deadline:
            await asyncio.sleep(.02)
        self.assertEqual(self.sim.state()['state'], 'moving')
        second_args = move('second', relative=True, x=0, y=0, z=.03)
        second = await self.runtime.arm_move(second_args)
        self.assertTrue(second['accepted'], second)
        old = await task
        self.assertTrue(old['accepted'])
        self.assertTrue(stopped_pose)
        self.sim.wait(lambda arm: arm['state'] == 'holding')
        np.testing.assert_allclose(self.hand('left', False), stopped_pose[-1] + [0, 0, .03], atol=.004)
        saved = await self.runtime.arm_query('first', self.runtime.records['first'])
        self.assertEqual(saved['superseded_by'], 'second')
        again = await self.runtime.arm_move(first)
        self.assertEqual((again['status'], again['replayed']), ('cancelled', True))
        self.assertEqual(self.backend.arm_ops().count('arm_move'), 2)
        self.assertEqual(self.backend.arm_ops().count('arm_release'), 0)

    async def test_replacement_during_ik_never_submits_the_old_plan(self):
        import threading
        from unittest.mock import patch
        from agent_harness.official_arm_ik import request_plan
        searching, resume = threading.Event(), threading.Event()

        def delayed_plan(*args, **kwargs):
            searching.set()
            if not resume.wait(4):
                raise AssertionError("path search was not released")
            return request_plan(*args, **kwargs)

        with patch('agent_harness.official_arm_ik.request_plan', side_effect=delayed_plan):
            first = asyncio.create_task(self.runtime.arm_move(move('planning')))
            try:
                self.assertTrue(await asyncio.to_thread(searching.wait, 3))
                replacement = move('replacement', relative=True, x=0, y=0, z=.03)
                next_move = asyncio.create_task(self.runtime.arm_move(replacement))
                duplicate = asyncio.create_task(self.runtime.arm_move(replacement))
                await asyncio.sleep(0)
            finally:
                resume.set()
            old = await first
            new = await next_move
            replay = await duplicate
        self.assertEqual((old['status'], old['dispatched'], old['superseded_by']), ('cancelled', False, 'replacement'))
        self.assertTrue(new['accepted'], new)
        self.assertTrue(replay['replayed'])
        self.assertEqual(self.backend.arm_ops().count('arm_move'), 1)

    async def test_foreign_trajectory_is_never_cancelled(self):
        await self.runtime.arm_move(move('ours'))
        original = self.backend.request
        def another_owner(payload, timeout_ms=0):
            reply = original(payload, timeout_ms)
            if isinstance(payload, dict) and payload.get('op') == 'arm_state':
                reply['arm'].update(state='moving', trajectory={'active': True, 'owner': 'foreign', 'id': 'wire'})
            return reply
        self.runtime.request = another_owner
        refused = await self.runtime.arm_move(move('new'))
        self.assertEqual((refused['error'], refused['dispatched']), ('arm_reservation_owner_mismatch', False))
        self.assertNotIn('arm_cancel', self.backend.arm_ops())

    async def test_new_unplannable_target_still_ends_the_old_motion(self):
        from unittest.mock import patch
        from agent_harness.arm_plan import ArmPlanError
        moving = move('supersede-me', x=.2, y=.3, z=.35, speed_m_s=.01)
        accepted = await self.runtime.arm_move(moving)
        self.assertEqual(accepted['status'], 'executing')
        with patch('agent_harness.official_arm_ik.request_health',
                   side_effect=ArmPlanError('official_ik_unavailable', 'unavailable')):
            new = await self.runtime.arm_move(move('no-ik'))
        self.assertEqual((new['error'], new['dispatched']), ('official_ik_unavailable', False))
        old = await self.runtime.arm_query('supersede-me', self.runtime.records['supersede-me'])
        self.assertEqual((old['status'], old['superseded_by']), ('cancelled', 'no-ik'))
        self.assertEqual(self.sim.state()['state'], 'holding')
        self.assertEqual(self.backend.arm_ops().count('arm_move'), 1)

    async def test_accepted_arm_trajectory_allows_immediate_step_from_the_next_tool_call(self):
        original = self.backend.request
        step_states = []

        def with_step_outlet(payload, timeout_ms=0):
            if isinstance(payload, dict) and payload.get('op') == 'arm_state' and payload.get('owner'):
                return {**original(payload, timeout_ms), 'arm_reservation_id': 'regular',
                        'arm_step_sequence': time.monotonic_ns()}
            if isinstance(payload, dict) and payload.get('op') == 'arm_step':
                step_states.append(self.sim.state()['state'])
                return {'ok': True, 'accepted': True, 'status': 'finished'}
            return original(payload, timeout_ms)

        self.runtime.request = with_step_outlet
        moving = await self.runtime.arm_move(move(
            'reach', x=.2, y=.3, z=.35, speed_m_s=.02))
        self.assertEqual(moving['status'], 'executing')
        self.assertNotIn('arm_query', self.backend.arm_ops())
        step = await self.runtime.arm_step({
            'request_id': 'adjust', 'reason': 'apply body adjustment during reach', 'left_m': .05})
        self.assertEqual((step['status'], step_states), ('finished', ['moving']))

    async def test_robot_stop_fences_an_arm_move_whose_reply_was_lost(self):
        await self.runtime.arm_move(move('m1'))
        self.sim.wait(lambda arm: arm['state'] == 'holding')
        original = self.backend.request
        held_back = []

        def never_delivered(payload, timeout_ms=0):
            if isinstance(payload, dict) and payload.get('op') == 'arm_move':
                held_back.append(copy.deepcopy(payload))      # stuck somewhere on the way to the outlet
                return {'ok': False, 'error': 'bridge_unavailable', 'transport_unknown': True}
            return original(payload, timeout_ms)
        self.runtime.request = never_delivered
        lost = await self.runtime.arm_move(move('lost', z=0.3))
        self.assertTrue(lost['arm_outcome_unknown'])
        self.runtime.request = original
        stopped = await self.runtime.arm_stop('stop')
        self.assertTrue(stopped['ok'], stopped)
        cancels = [call for call in self.backend.calls if isinstance(call, dict) and call.get('op') == 'arm_cancel']
        self.assertEqual([call['id'] for call in cancels], [held_back[0]['id'], ''])
        resolved = await self.runtime.arm_query('lost', self.runtime.records['lost'])
        self.assertEqual((resolved['status'], resolved['arm_outcome_unknown']), ('cancelled', False))
        # The delayed request finally reaches the outlet: it must not run.
        before = self.sim.state()['q_cmd']
        late = self.sim.client.request(held_back[0])
        self.assertFalse(late['accepted'])
        self.assertEqual(late['reason'], 'cancelled_before_acceptance')
        self.assertEqual(self.sim.state()['q_cmd'], before)
        # And the session can command the arm again.
        after = await self.runtime.arm_move(move('next', z=0.28))
        self.assertTrue(after['accepted'], after)

    async def test_a_stop_or_release_that_never_reached_the_outlet_is_not_reported_as_done(self):
        # Something between the runtime and the arm outlet refuses to forward the request
        # (a wrapper's task gate, for instance). The arm may well be moving.
        task = asyncio.create_task(self.runtime.arm_move(
            move('long', x=0.2, y=0.3, z=0.35, speed_m_s=0.01)))
        deadline = time.monotonic() + 5
        while self.sim.state().get('state') != 'moving' and time.monotonic() < deadline:
            await asyncio.sleep(0.02)
        original = self.runtime.request

        def held_back(payload, timeout_ms=0):
            if isinstance(payload, dict) and payload.get('op') in ('arm_cancel', 'arm_release'):
                return {'ok': False, 'accepted': False, 'error': 'task_gate_closed', 'dispatched': False}
            return original(payload, timeout_ms)
        self.runtime.request = held_back
        stopped = await self.runtime.arm_stop('stop')
        self.assertFalse(stopped['ok'], stopped)
        self.assertEqual(stopped, {'ok': False, 'cancelled': False, 'error': 'task_gate_closed'})
        self.assertEqual(self.sim.state()['state'], 'moving', 'the test transport should not have stopped the arm')
        # With the way open again the same stop goes through.
        self.runtime.request = original
        stopped = await self.runtime.arm_stop('stop')
        self.assertTrue(stopped['ok'] and stopped['cancelled'], stopped)
        receipt = await task
        self.assertTrue(receipt['accepted'])
        # The same for handing the arms back.
        await lower_both(self.runtime, self.sim)
        self.runtime.request = held_back
        released = await self.runtime.arm_release({'request_id': 'r', 'reason': 'done'})
        self.assertFalse(released['ok'], released)
        self.assertEqual(released['error'], 'task_gate_closed')
        self.assertFalse(released.get('released'))
        self.assertTrue(self.runtime.arm_engaged)
        self.sim.wait(lambda arm: arm['state'] == 'holding')
        self.runtime.request = original
        released = await self.runtime.arm_release({'request_id': 'r2', 'reason': 'done'})
        self.assertTrue(released['released'], released)

    async def test_handheld_interrupts_the_move_and_prevents_another_move(self):
        task = asyncio.create_task(self.runtime.arm_move(
            move('h', x=0.2, y=0.3, z=0.35, speed_m_s=0.03)))
        deadline = time.monotonic() + 5
        while self.sim.state().get('state') != 'moving' and time.monotonic() < deadline:
            await asyncio.sleep(0.02)
        self.sim.sim(takeover=True)
        receipt = await task
        self.assertTrue(receipt['accepted'])
        self.sim.wait(lambda arm: arm.get('hold') == 'manual_takeover')
        status, _ = await self.runtime.call('robot_status', {})
        self.assertEqual((status['arm']['engaged'], status['arm']['hold']), (True, 'manual_takeover'))
        refused = await self.runtime.arm_move(move('during', x=0, y=0, z=0.03, relative=True))
        self.assertFalse(refused['ok'])
        self.assertEqual(refused['error'], 'manual_takeover')

    async def test_controller_leaving_walking_state_gives_the_arms_back(self):
        await self.runtime.arm_move(move('m1'))
        self.sim.sim(walking=False)
        self.sim.wait(lambda arm: arm['state'] == 'released')
        status, _ = await self.runtime.call('robot_status', {})
        self.assertEqual((status['arm']['engaged'], status['arm']['fault'], status['arm']['controller_walking']),
                         (False, 'controller_not_ready', False))
        refused = await self.runtime.arm_move(move('m2', z=0.3))
        self.assertEqual((refused['error'], refused['reason'], refused['dispatched']),
                         ('arm_unavailable', 'controller_not_ready', False))
        self.sim.sim(walking=True)
        again = await self.runtime.arm_move(move('m3', z=0.3))
        self.assertTrue(again['accepted'], again)

    async def test_an_arm_that_does_not_follow_stops_for_tracking_error(self):
        await self.runtime.arm_move(move('m1'))
        self.sim.wait(lambda arm: arm['state'] == 'holding')
        self.sim.sim(follow=False)
        await self.runtime.arm_move(move('stuck', x=0.25, y=0.3, z=0.35))
        self.sim.wait(lambda arm: arm.get('fault') == 'tracking_error')
        np.testing.assert_allclose(self.hand('left', False), [.33, .22, .25], atol=5e-3)

    async def test_release_hands_the_arms_back(self):
        await self.runtime.arm_move(move('m1'))
        refused = await self.runtime.arm_release({'request_id': 'raised', 'reason': 'done'})
        self.assertEqual(refused['error'], 'arms_not_lowered')
        self.assertFalse(refused['released'])
        self.assertTrue(self.sim.state()['engaged'])
        await lower_both(self.runtime, self.sim)
        released = await self.runtime.arm_release({'request_id': 'r1', 'reason': 'done'})
        self.assertTrue(released['released'], released)
        self.assertTrue(released['arms_lowered'])
        self.assertEqual(self.sim.state()['weight'], 0.0)

    async def test_replacement_fences_a_delayed_command_before_using_its_own_target(self):
        await self.runtime.arm_move(move('m1'))
        self.sim.wait(lambda arm: arm['state'] == 'holding')
        original = self.backend.request

        delayed = []
        def lose_move(payload, timeout_ms=0):
            if isinstance(payload, dict) and payload.get('op') == 'arm_move':
                delayed.append(copy.deepcopy(payload))
                return {'ok': False, 'error': 'bridge_unavailable', 'transport_unknown': True}
            return original(payload, timeout_ms)
        self.runtime.request = lose_move
        lost = await self.runtime.arm_move(move('lost', z=0.3))
        self.assertTrue(lost['arm_outcome_unknown'])
        self.runtime.request = original
        missing = await self.runtime.arm_query('lost', self.runtime.records['lost'])
        self.assertTrue(missing['arm_outcome_unknown'])
        goal, _ = await self.runtime.call('robot_goal', {'request_id': 'g', 'reason': 'walk', 'x': 2, 'y': 1})
        self.assertTrue(goal['accepted'])
        after = await self.runtime.arm_move(move('next', z=0.28))
        self.assertTrue(after['accepted'], after)
        resolved = await self.runtime.arm_query('lost', self.runtime.records['lost'])
        self.assertEqual((resolved['accepted'], resolved['status'], resolved['superseded_by']),
                         (False, 'cancelled', 'next'))
        late = self.sim.client.request(delayed[0])
        self.assertEqual((late['accepted'], late['reason']), (False, 'cancelled_before_acceptance'))


@unittest.skipUnless(simulator_binary(), 'needs g1_arm_outlet_sim built with navigation_bridge')
class ArmThroughBridgeDispatchTests(unittest.IsolatedAsyncioTestCase):
    async def test_the_real_bridge_dispatcher_carries_the_arm_tools(self):
        sim = Simulator(scale=20)
        self.addCleanup(sim.close)

        class Node:
            arm = sim.client
        fallback = ArmBackend()

        def request(payload, timeout_ms=0):
            if isinstance(payload, dict) and str(payload.get('op', '')).startswith('arm_'):
                return json.loads(bridge.encode_response(json.dumps(payload), Node(), None, None, None))
            return fallback.request(payload, timeout_ms)
        runtime = RobotRuntime(request=request, controller='official')
        receipt = await runtime.arm_move(move('m1'))
        self.assertTrue(receipt['accepted'], receipt)
        await lower_both(runtime, sim)
        released = await runtime.arm_release({'request_id': 'r', 'reason': 'done'})
        self.assertTrue(released['released'], released)


if __name__ == '__main__':
    unittest.main()
