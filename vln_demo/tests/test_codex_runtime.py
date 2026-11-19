"""No hardware: contract, receipt recovery, snapshot geometry and concurrency."""
import asyncio
import base64
import copy
import math
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock

from agent_harness.codex_runtime import RobotRuntime


GEOMETRY = {'xmin': -5, 'xmax': 5, 'ymin': -5, 'ymax': 5,
            'pixels_per_metre': 10, 'plot_rect': [20, 30, 120, 130],
            'view_shape': 'rectangle'}


class Backend:
    def __init__(self, backend='lidar'):
        self.state = {'ok': True, 'fresh': True, 'ready': True, 'map_session_id': 'map-1',
                      'bridge_session_id': 'bridge-1', 'control_epoch': 3, 'pose': {'x': 0, 'y': 0},
                      'manual_latched': False, 'status': 'executing'}
        self.calls = []
        self.unknown = False
        self.lose_receipt = False
        self.deferred = False
        self.receipts = {}
        self.image = base64.b64encode(b'original png bytes').decode()

    def request(self, payload, timeout_ms=0):
        self.calls.append(copy.deepcopy(payload))
        if isinstance(payload, str):
            if payload == 'snapshot':
                return {'ok': True, 'sensors': {'phone': {'age_ms': 20}}}
            if payload in {'pocket3_state', 'pocket4_state'}:
                return {'ok': True, 'fresh': True, 'age_ms': 20, 'roll_deg': 0}
            return {'ok': True, 'fresh': True, 'jpeg_base64': self.image, 'age_ms': 20}
        op = payload['op']
        if op in {'status', 'lidar_state'}:
            return copy.deepcopy(self.state)
        if op == 'observe_lidar':
            return {**copy.deepcopy(self.state), 'snapshot_id': 'snap-1', 'image_base64': self.image,
                    'views': {payload['view']: copy.deepcopy(GEOMETRY)}}
        if op == 'archive_information':
            return {'ok': True, 'information_archive': {'status': 'queued',
                    'observation_id': payload['observation_id']}}
        if op in {'set_lidar_goal', 'manage_lidar_queue', 'manage_lidar_queue_v2', 'direct_step', 'manual_step'}:
            key = 'bridge_session_id' if op == 'direct_step' else 'map_session_id'
            if op == 'direct_step' and (payload.get(key) != self.state[key] or payload['control_epoch'] != self.state['control_epoch']):
                return {'ok': False, 'accepted': False, 'error': 'control_changed'}
            if self.state.get('manual_latched') or self.state.get('operator_paused') or (op == 'direct_step' and not self.state.get('ready')):
                return {'ok': False, 'accepted': False, 'error': 'navigation_not_ready'}
            rid = payload.get('goal_id', payload.get('request_id'))
            reply = {'ok': not self.unknown, 'accepted': not self.unknown, 'status': 'executing',
                     'command_outcome_unknown': self.unknown}
            if op == 'manual_step':
                reply['kind'] = 'manual_step'
            if self.deferred and op != 'manual_step':
                reply = {'ok': True, 'accepted': True, 'status': 'deferred', 'deferred': True,
                         'reason': 'navigation_restarting'}
            self.receipts[rid] = reply
            if self.lose_receipt:
                return {'ok': False, 'error': 'bridge_unavailable', 'transport_unknown': True}
            return reply
        if op in {'query_lidar_goal', 'direct_query', 'query_manual_step'}:
            rid = payload.get('goal_id', payload.get('request_id'))
            return {**self.receipts.get(rid, {}), 'found': rid in self.receipts}
        if op in {'cancel_lidar_goal', 'direct_cancel', 'cancel_manual_step'}:
            return {'ok': True, 'cancelled': True}
        return {'ok': False, 'error': 'unexpected_request'}

    def motions(self):
        return [x for x in self.calls if isinstance(x, dict) and x['op'] in {
            'set_lidar_goal', 'manage_lidar_queue', 'manage_lidar_queue_v2', 'direct_step', 'manual_step'}]


class RuntimeTests(unittest.IsolatedAsyncioTestCase):
    def runtime(self, backend='lidar', **kw):
        fake = Backend(backend)
        runtime = RobotRuntime(backend, request=fake.request, **kw)
        return runtime, fake

    async def args(self, runtime, name='robot_goal', rid='one'):
        token = (await runtime.status())['observation_token']
        return {'request_id': rid, 'observation_token': token, 'reason': 'test',
                **({'segments': [{'forward_m': .5}]} if name == 'robot_move' else {'x': 2, 'y': 1})}

    async def test_compact_state_has_no_image_or_phone_fallback(self):
        runtime, fake = self.runtime()
        data, images = await runtime.call('robot_status', {})
        self.assertTrue(data['ok'])
        self.assertTrue(data['observation_token'])
        self.assertEqual(images, [])
        self.assertEqual(fake.calls, [{'op': 'lidar_state'}])
        self.assertLess(len(str(data)), 1000)

    async def test_lidar_backend_runs_manual_step_through_the_actuator_bridge(self):
        runtime, fake = self.runtime()
        args = await self.args(runtime, 'robot_move')
        first, _ = await runtime.call('robot_move', args)
        self.assertTrue(first['accepted'], first)
        self.assertEqual(first['status'], 'executing')
        self.assertEqual(first['kind'], 'manual_step')
        self.assertFalse(first['command_outcome_unknown'])
        sent = fake.motions()[0]
        self.assertEqual(sent['op'], 'manual_step')
        self.assertEqual(sent['owner_id'], runtime.owner)
        self.assertEqual(sent['map_session_id'], 'map-1')
        # 0.5 m at the default full forward speed (1.0 m/s) plus the startup lag.
        self.assertEqual(len(sent['segments']), 1)
        segment = sent['segments'][0]
        self.assertEqual((segment['lx'], segment['rx']), (0.0, 0.0))
        self.assertAlmostEqual(segment['ly'], 1.0, places=3)
        self.assertAlmostEqual(segment['duration_s'], .5 / 1.0 + .2, places=3)
        self.assertTrue(all(type(segment[k]) is float for k in ('lx', 'ly', 'rx', 'duration_s')),
                        'segment values reach ROS as float64')
        self.assertEqual(sent['reason'], 'test')
        self.assertEqual(sent['archive_context']['request_id'], 'one')
        self.assertEqual(first['plan']['predicted_body_displacement'],
                         {'forward_m': .5, 'left_m': 0.0, 'turn_deg': 0.0})
        self.assertNotIn('segments', first, 'raw joystick values are not echoed to the model')
        again, _ = await runtime.call('robot_move', args)
        self.assertTrue(again['replayed'])
        queried, _ = await runtime.call('robot_query', {'request_id': 'one'})
        self.assertTrue(queried['found'])
        # Queried and stopped at the actuator bridge, which outlives lidar restarts.
        self.assertEqual([p['op'] for p in fake.calls if p['op'] != 'lidar_state'],
                         ['manual_step', 'query_manual_step'])
        stopped, _ = await runtime.call('robot_stop', {'reason': 'done'})
        self.assertTrue(stopped['ok'])
        self.assertEqual([p['op'] for p in fake.calls[-2:]], ['cancel_lidar_goal', 'cancel_manual_step'])
        self.assertTrue(all(p['owner_id'] == fake.calls[-1]['owner_id'] for p in fake.calls[-2:]))

    async def test_direct_move_works_without_lidar_and_stop_tolerates_absent_parts(self):
        runtime, fake = self.runtime()
        # Lidar group down: the bridge still reports the actuator outlet.
        fake.state = {'ok': False, 'error': 'navigation_not_received', 'lidar_available': False,
                      'lidar_reason': 'lidar_navigation_not_running',
                      'control': {'available': True, 'manual_step': None}}
        status, _ = await runtime.call('robot_status', {})
        self.assertFalse(status['state']['lidar_available'])
        self.assertTrue(status['state']['control']['available'])
        self.assertTrue(status['observation_token'], 'no token without lidar: direct moves would be impossible')
        moved, _ = await runtime.call('robot_move', {'request_id': 'blind', 'reason': 'lidar down',
                                                    'observation_token': status['observation_token'],
                                                    'segments': [{'forward_m': 1.0}]})
        self.assertTrue(moved['accepted'], moved)
        self.assertEqual(fake.motions()[-1]['map_session_id'], '')
        original = fake.request

        def lidar_absent(payload, timeout_ms=0):
            if isinstance(payload, dict) and payload.get('op') == 'cancel_lidar_goal':
                return {'ok': False, 'error': 'navigation_service_unavailable', 'dispatched': False}
            return original(payload, timeout_ms)
        runtime.request = lidar_absent
        stopped, _ = await runtime.call('robot_stop', {'reason': 'done'})
        self.assertTrue(stopped['ok'], stopped)
        self.assertTrue(stopped['manual_step_cancelled'] or stopped['direct_stop']['ok'])

    async def test_receipts_report_how_stale_the_observation_was_and_how_far_the_robot_moved(self):
        runtime, fake = self.runtime()
        original = fake.request

        def moving_robot(payload, timeout_ms=0):
            reply = original(payload, timeout_ms)
            if isinstance(payload, dict) and payload.get('op') == 'set_lidar_goal':
                reply = {**reply, 'dispatch_pose': {'x': 7.0, 'y': 0.0, 'yaw_deg': 180.0, 'map_session_id': 'map-1'},
                         'relative_now': {'available': True, 'forward_m': -7.0, 'left_m': 0.0, 'behind': True}}
            return reply
        runtime.request = moving_robot
        receipt, _ = await runtime.call('robot_goal', await self.args(runtime))
        self.assertTrue(receipt['accepted'])
        self.assertGreaterEqual(receipt['observation_age_s'], 0.0)
        self.assertEqual(receipt['moved_since_observation_m'], 7.0, 'distance from the observed pose to the dispatch pose')
        self.assertTrue(receipt['relative_now']['behind'])
        queried, _ = await runtime.call('robot_query', {'request_id': 'one'})
        self.assertTrue(queried['found'])

    async def test_move_amounts_become_one_continuous_sequence(self):
        runtime, fake = self.runtime()
        args = {**await self.args(runtime, 'robot_move'),
                'segments': [{'turn_deg': -30}, {'forward_m': 2.0, 'speed_m_s': .8}, {'left_m': .3}]}
        result, _ = await runtime.call('robot_move', args)
        self.assertTrue(result['accepted'], result)
        segments = fake.motions()[0]['segments']
        self.assertEqual(len(segments), 3)
        self.assertGreater(segments[0]['rx'], 0, 'a right turn is a positive rx')
        self.assertLess(segments[2]['lx'], 0, 'a move to the left is a negative lx')
        self.assertAlmostEqual(segments[1]['ly'], .15 + .85 * .8, places=3)
        plan = result['plan']
        self.assertEqual([s['index'] for s in plan['segments']], [1, 2, 3])
        self.assertAlmostEqual(plan['total_duration_s'], sum(s['duration_s'] for s in segments), places=2)
        moved = plan['predicted_body_displacement']
        self.assertAlmostEqual(moved['turn_deg'], -30.0)
        self.assertAlmostEqual(moved['forward_m'], 2 * math.cos(math.radians(30)) + .3 * math.sin(math.radians(30)), places=2)

    async def test_lidar_manual_step_needs_an_observation_of_this_owner(self):
        runtime, fake = self.runtime()
        args = {**await self.args(runtime, 'robot_move'), 'observation_token': 'never-issued'}
        refused, _ = await runtime.call('robot_move', args)
        self.assertIn('observation_token_unknown', refused['error'])
        self.assertEqual(fake.motions(), [])
        goal, _ = await runtime.call('robot_goal', {'request_id': 'g', 'reason': 'test', 'x': 1, 'y': 0})
        self.assertTrue(goal['accepted'], 'metric queue goals still need no token')

    async def test_manual_step_unsupported_by_an_old_bridge_is_definitive(self):
        fake = Backend()
        def request(payload, timeout_ms=0):
            if isinstance(payload, dict) and payload['op'] == 'manual_step':
                return {'ok': False, 'error': 'unknown request'}
            return fake.request(payload, timeout_ms)
        runtime = RobotRuntime('lidar', request=request)
        result, _ = await runtime.call('robot_move', await self.args(runtime, 'robot_move'))
        self.assertEqual(result['error'], 'manual_step_unsupported')
        self.assertFalse(result['command_outcome_unknown'])
        goal, _ = await runtime.call('robot_goal', {'request_id': 'g', 'reason': 'test', 'x': 1, 'y': 0})
        self.assertTrue(goal['accepted'], 'a definitive refusal does not fence later commands')

    async def test_deferred_queue_receipt_is_accepted_and_does_not_fence_later_writes(self):
        runtime, fake = self.runtime()
        fake.deferred = True
        held, _ = await runtime.call('robot_set_final', {'request_id': 'f', 'reason': 'test', 'waypoint_id': 'f',
                                                         'x': 2, 'y': 0, 'clear_intermediates': True})
        self.assertEqual(held['status'], 'deferred')
        self.assertTrue(held['accepted'] and held['deferred'])
        self.assertFalse(held['command_outcome_unknown'])
        more, _ = await runtime.call('robot_add_waypoint', {'request_id': 'w', 'reason': 'test', 'waypoint_id': 'w',
                                                            'x': 1, 'y': 0})
        self.assertEqual(more['status'], 'deferred')
        self.assertEqual(len(fake.motions()), 2)

    async def test_status_records_the_selection_and_reads_sensor_health_only_on_request(self):
        backend = Backend()
        runtime = RobotRuntime(request=backend.request)
        plain, _ = await runtime.call('robot_status', {})
        self.assertNotIn('sections', plain)
        self.assertNotIn('sensors', plain)
        self.assertNotIn('snapshot', backend.calls)
        chosen, _ = await runtime.call('robot_status', {'sections': ['pose', 'sensors']})
        self.assertEqual(chosen['sections'], ['pose', 'sensors'])
        self.assertEqual(chosen['sensors'], {'phone': {'age_ms': 20}})
        self.assertEqual(backend.calls.count('snapshot'), 1)
        # The runtime's own result is whole whatever was selected: the host, the archive and
        # the motion binding read it. The selection is applied where the reply goes to the model.
        self.assertEqual(chosen['state'], plain['state'])
        self.assertIn(chosen['observation_token'], runtime.tokens)
        for refused in ({'sections': []}, {'sections': ['arm']}, {'sections': ['arm_joints']}, {'detail': True}):
            reply, _ = await runtime.call('robot_status', refused)
            self.assertFalse(reply['ok'], refused)
        internal = await runtime.status(detail=True)
        self.assertIn('sensors', internal)

    async def test_status_keeps_restore_and_manual_step_fields(self):
        runtime, fake = self.runtime()
        fake.state.update(restored=True, restore_pending=False, restore_count=1, restored_from_session='map-0',
                          session_lineage={'previous_session': 'map-0'}, manual_step={'request_id': 'm', 'active': True},
                          deferred_writes={'pending': 0, 'expired': 0, 'replayed': 2, 'pending_ids': []})
        data, _ = await runtime.call('robot_status', {})
        state = data['state']
        self.assertTrue(state['restored'])
        self.assertEqual(state['restored_from_session'], 'map-0')
        self.assertEqual(state['session_lineage']['previous_session'], 'map-0')
        self.assertTrue(state['manual_step']['active'])
        self.assertEqual(state['deferred_writes']['replayed'], 2)

    async def test_acceptance_does_not_wait_for_completion_and_same_id_never_resends(self):
        runtime, fake = self.runtime('direct')
        args = await self.args(runtime, 'robot_move')
        first, _ = await runtime.call('robot_move', args)
        self.assertTrue(first['accepted'])
        self.assertEqual(first['status'], 'executing')
        self.assertFalse(first['waited_for_arrival'])
        second, _ = await runtime.call('robot_move', args)
        self.assertTrue(second['replayed'])
        conflict, _ = await runtime.call('robot_move', {**args, 'segments': [{'forward_m': .6}]})
        self.assertEqual(conflict['error'], 'request_id_conflict')
        self.assertEqual(len(fake.motions()), 1)
        self.assertEqual([p['op'] for p in fake.calls], ['status', 'direct_step'])

    async def test_unknown_publish_exception_blocks_new_ids_even_after_query_found(self):
        runtime, fake = self.runtime('direct')
        fake.unknown = True
        args = await self.args(runtime, 'robot_move')
        first, _ = await runtime.call('robot_move', args)
        self.assertTrue(first['command_outcome_unknown'])
        queried, _ = await runtime.call('robot_query', {'request_id': 'one'})
        self.assertTrue(queried['command_outcome_unknown'])
        refused, _ = await runtime.call('robot_move', {**args, 'request_id': 'two'})
        self.assertIn('unresolved_motion', refused['error'])
        owner = runtime.owner
        stopped, _ = await runtime.call('robot_stop', {'reason': 'cancel'})
        self.assertTrue(stopped['ok'])
        self.assertNotEqual(runtime.owner, owner)
        self.assertEqual(runtime.tokens, {})
        queried, _ = await runtime.call('robot_query', {'request_id': 'one'})
        self.assertEqual(queried['status'], 'cancelled')
        self.assertFalse(queried['command_outcome_unknown'])
        self.assertEqual(len(fake.motions()), 1)

    async def test_lost_reply_persisted_before_transport_and_recovered_without_resend(self):
        writes = []
        runtime, fake = self.runtime(checkpoint=lambda state: writes.append(copy.deepcopy(state)))
        fake.lose_receipt = True
        args = await self.args(runtime)
        await runtime.call('robot_goal', args)
        pending = [s for s in writes if s['records'].get('one', {}).get('receipt', {}).get('error') == 'receipt_pending']
        self.assertTrue(pending)
        recovered = RobotRuntime('lidar', request=fake.request, saved=pending[-1])
        reply, _ = await recovered.call('robot_goal', args)
        self.assertTrue(reply['command_outcome_unknown'])
        query, _ = await recovered.call('robot_query', {'request_id': 'one'})
        self.assertTrue(query['accepted'])
        self.assertFalse(query['command_outcome_unknown'])
        self.assertEqual(len(fake.motions()), 1)

    async def test_known_unsent_request_does_not_require_reconciliation(self):
        runtime, fake = self.runtime()
        args = await self.args(runtime)
        original = fake.request

        def request(payload, timeout_ms):
            if isinstance(payload, dict) and payload['op'] == 'set_lidar_goal':
                return {'ok': False, 'accepted': False, 'dispatched': False,
                        'error': 'navigation_service_unavailable'}
            return original(payload, timeout_ms)

        runtime.request = request
        rejected, _ = await runtime.call('robot_goal', args)
        self.assertFalse(rejected['command_outcome_unknown'])
        runtime.request = original
        accepted, _ = await runtime.call('robot_goal', {**args, 'request_id': 'new'})
        self.assertTrue(accepted['accepted'])

    async def test_lidar_metadata_health_do_not_gate_and_manual_is_enforced_by_receiver(self):
        for key, value in [('control_epoch', 4), ('map_session_id', 'map-2'), ('ready', False), ('manual_latched', True)]:
            runtime, fake = self.runtime()
            args = await self.args(runtime)
            fake.state[key] = value
            data, _ = await runtime.call('robot_goal', args)
            self.assertEqual(data['ok'], key != 'manual_latched', key)
            self.assertEqual([p['op'] for p in fake.calls], ['lidar_state', 'set_lidar_goal'], key)

    async def test_lidar_absolute_goals_do_not_require_observation_or_fresh_binding(self):
        now = [10.0]
        runtime, fake = self.runtime(clock=lambda: now[0])
        args = await self.args(runtime)
        now[0] = 41
        reply, _ = await runtime.call('robot_goal', args)
        self.assertTrue(reply['accepted'])
        self.assertEqual(reply['timing']['observation_to_submit_ms'], 31000)
        reply, _ = await runtime.call('robot_goal', {**args, 'request_id': 'new', 'observation_token': 'invented'})
        self.assertTrue(reply['accepted'])
        reply, _ = await runtime.call('robot_goal', {'request_id': 'bare', 'reason': 'test', 'x': 3, 'y': 1})
        self.assertTrue(reply['accepted'])
        self.assertEqual(len(fake.motions()), 3)

    async def test_body_relative_lidar_goal_rotates_current_pose_and_replays_original_target(self):
        runtime, fake = self.runtime()
        fake.state.update(lidar_available=True, pose={'x': 2.0, 'y': 3.0, 'yaw': math.pi / 2})
        args = {'request_id': 'body-target', 'reason': 'test', 'method': 'lidar',
                'forward_m': 1.25, 'left_m': 0.5}
        first, _ = await runtime.call('robot_relative_goal', args)
        self.assertTrue(first['accepted'], first)
        self.assertEqual(first['relative_goal'], {'method': 'lidar', 'forward_m': 1.25, 'left_m': 0.5})
        self.assertEqual([call['op'] for call in fake.calls], ['lidar_state', 'set_lidar_goal'])
        sent = fake.motions()[0]
        self.assertAlmostEqual(sent['x'], 1.5)
        self.assertAlmostEqual(sent['y'], 4.25)
        self.assertEqual((sent['map_session_id'], sent['control_epoch']), ('map-1', 3))
        self.assertFalse(sent['has_yaw'])
        self.assertEqual(sent['archive_context']['tool'], 'robot_relative_goal')
        self.assertEqual(first['target'], {'x': sent['x'], 'y': sent['y']})

        fake.state['pose'] = {'x': 50.0, 'y': 60.0, 'yaw': -1.0}
        replay, _ = await runtime.call('robot_relative_goal', args)
        self.assertTrue(replay['replayed'])
        self.assertEqual(replay['target'], first['target'])
        self.assertEqual(len(fake.calls), 2, 'replay neither reanchors nor dispatches')
        conflict, _ = await runtime.call('robot_relative_goal', {**args, 'forward_m': 2.0})
        self.assertEqual(conflict['error'], 'request_id_conflict')
        queried, _ = await runtime.call('robot_query', {'request_id': 'body-target'})
        self.assertTrue(queried['found'])
        self.assertEqual(queried['relative_goal'], first['relative_goal'])
        self.assertEqual(fake.calls[-1]['op'], 'query_lidar_goal')

    async def test_body_relative_lidar_goal_with_token_uses_its_pose_and_heading(self):
        runtime, fake = self.runtime()
        fake.state.update(lidar_available=True, pose={'x': 2.0, 'y': 3.0, 'yaw': math.pi / 2})
        token = (await runtime.status())['observation_token']
        saved = RobotRuntime(request=fake.request, saved=runtime.export())
        fake.state['pose'] = {'x': 4.0, 'y': 6.0, 'yaw': 0.0}
        reply, _ = await saved.call('robot_relative_goal', {
            'request_id': 'anchored', 'reason': 'test', 'method': 'lidar', 'left_m': 1.0,
            'observation_token': token})
        self.assertTrue(reply['accepted'], reply)
        self.assertAlmostEqual(fake.motions()[0]['x'], 1.0)
        self.assertAlmostEqual(fake.motions()[0]['y'], 3.0)
        self.assertEqual(reply['relative_goal'], {'method': 'lidar', 'forward_m': 0.0, 'left_m': 1.0})

    async def test_body_relative_lidar_goal_rejects_missing_invalid_or_stale_anchor(self):
        for changes in ({'pose': None}, {'pose': {'x': 2.0, 'y': 3.0}},
                        {'pose': {'x': 2.0, 'y': 3.0, 'yaw': True}},
                        {'pose': {'x': 2.0, 'y': 3.0, 'yaw': math.nan}},
                        {'fresh': False}, {'map_session_id': None}, {'control_epoch': None}):
            with self.subTest(changes=changes):
                runtime, fake = self.runtime()
                fake.state.update(lidar_available=True, pose={'x': 2.0, 'y': 3.0, 'yaw': 0.5})
                fake.state.update(changes)
                refused, _ = await runtime.call('robot_relative_goal', {
                    'request_id': 'no-anchor', 'reason': 'test', 'method': 'lidar', 'forward_m': 0.5})
                self.assertFalse(refused['ok'], refused)
                self.assertEqual(fake.motions(), [])
        runtime, fake = self.runtime()
        fake.state.update(lidar_available=True, pose={'x': 2.0, 'y': 3.0, 'yaw': 0.5})
        for token in ('invented', (await runtime.status())['observation_token']):
            with self.subTest(token=token):
                if token != 'invented':
                    # A token saved before this tool was installed carries x/y only.
                    del runtime.tokens[token]['pose']['yaw']
                refused, _ = await runtime.call('robot_relative_goal', {
                    'request_id': 'bad-token', 'reason': 'test', 'method': 'lidar', 'forward_m': 0.5,
                    'observation_token': token})
                self.assertFalse(refused['ok'], refused)
                self.assertEqual(fake.motions(), [])

    async def test_body_relative_direct_goal_uses_single_segment_on_each_backend(self):
        for backend, method, query_method in (('lidar', 'manual_step', 'query_manual_step'),
                                              ('direct', 'direct_step', 'direct_query')):
            with self.subTest(backend=backend):
                runtime, fake = self.runtime(backend)
                if backend == 'lidar':
                    # No map poses are required for an open-loop relative displacement.
                    fake.state = {'ok': False, 'lidar_available': False, 'control': {'available': True}}
                token = (await runtime.status())['observation_token']
                args = {'request_id': 'direct-target', 'reason': 'test', 'method': 'direct',
                        'forward_m': 0.3, 'left_m': -0.4, 'speed_m_s': 0.25, 'observation_token': token}
                result, _ = await runtime.call('robot_relative_goal', args)
                self.assertTrue(result['accepted'], result)
                self.assertEqual(result['relative_goal'],
                                 {'method': 'direct', 'forward_m': 0.3, 'left_m': -0.4})
                self.assertEqual(result['plan']['predicted_body_displacement'],
                                 {'forward_m': 0.3, 'left_m': -0.4, 'turn_deg': 0.0})
                sent = fake.motions()[0]
                self.assertEqual(sent['op'], method)
                if backend == 'lidar':
                    self.assertEqual(len(sent['segments']), 1)
                    sent = sent['segments'][0]
                self.assertGreater(sent['lx'], 0.0)
                self.assertGreater(sent['ly'], 0.0)
                self.assertEqual(sent['rx'], 0.0)
                queried, _ = await runtime.call('robot_query', {'request_id': 'direct-target'})
                self.assertTrue(queried['found'])
                self.assertEqual(queried['relative_goal'], result['relative_goal'])
                self.assertEqual(fake.calls[-1]['op'], query_method)

    async def test_body_relative_goal_rejects_empty_goal_invalid_method_or_observation(self):
        runtime, fake = self.runtime()
        args = {'request_id': 'invalid', 'reason': 'test'}
        for extra in ({'method': 'lidar'}, {'method': 'lidar', 'forward_m': 0, 'left_m': 0.0},
                      {'method': 'arc', 'forward_m': 1}, {'method': 'lidar', 'forward_m': math.inf},
                      {'method': 'lidar', 'forward_m': 1, 'speed_m_s': 0.25},
                      {'method': 'direct', 'forward_m': 1},
                      {'method': 'direct', 'forward_m': 1, 'observation_token': 'invented'}):
            with self.subTest(extra=extra):
                refused, _ = await runtime.call('robot_relative_goal', {**args, **extra})
                self.assertFalse(refused['ok'], refused)
                self.assertEqual(fake.motions(), [])

    async def test_stop_keeps_metric_goals_available_and_direct_binding_stays_required(self):
        runtime, fake = self.runtime()
        goal = {'request_id': 'first', 'reason': 'test', 'x': 1, 'y': 2}
        self.assertTrue((await runtime.call('robot_goal', goal))[0]['accepted'])
        self.assertTrue((await runtime.call('robot_stop', {'reason': 'stop'}))[0]['ok'])
        fake.state.update(map_session_id='other', control_epoch=999, ready=False)
        self.assertTrue((await runtime.call('robot_goal', {**goal, 'request_id': 'after'}))[0]['accepted'])
        direct, direct_fake = self.runtime('direct')
        args = await self.args(direct, 'robot_move')
        direct_fake.state['control_epoch'] += 1
        self.assertFalse((await direct.call('robot_move', args))[0]['ok'])
        args.update(request_id='unknown', observation_token='invented')
        self.assertIn('observation_token_unknown', (await direct.call('robot_move', args))[0]['error'])

    async def test_stop_explicitly_cancels_known_unresolved_lidar_id_before_owner_scope(self):
        runtime, fake = self.runtime()
        fake.unknown = True
        await runtime.call('robot_goal', {'request_id': 'one', 'reason': 'test', 'x': 1, 'y': 2})
        wire_id = runtime.records['one']['wire_id']
        self.assertTrue((await runtime.call('robot_stop', {'reason': 'stop'}))[0]['ok'])
        cancels = [p for p in fake.calls if isinstance(p, dict) and p['op'] == 'cancel_lidar_goal']
        self.assertEqual([p['goal_id'] for p in cancels], [wire_id, ''])

    async def test_metric_goals_do_not_require_identity_metadata(self):
        runtime, fake = self.runtime()
        fake.state.update(map_session_id=None, control_epoch=None)
        result, _ = await runtime.call('robot_goal', {
            'request_id': 'metric-only', 'reason': 'test', 'x': 1, 'y': 2})
        self.assertTrue(result['accepted'])
        self.assertEqual(fake.motions()[0]['map_session_id'], '')
        self.assertEqual(fake.motions()[0]['control_epoch'], 0)

    async def test_internal_pocket_observation_retains_original_images_and_state(self):
        runtime, fake = self.runtime()
        result, images = await runtime.observe(
            ['pocket3', 'pocket3_hd', 'camera_state'], include_state=True)
        self.assertTrue(result['ok'], result)
        self.assertEqual([image['source'] for image in images], ['pocket3', 'pocket3_hd'])
        self.assertTrue(all(image['data'] == fake.image for image in images))
        self.assertEqual([item['image_indices'] for item in result['observations']], [[0], [1], []])
        self.assertTrue(result['robot']['observation_token'])
        self.assertEqual(fake.motions(), [])

    async def test_metric_goals_keep_coordinates_without_map_observation(self):
        target = {'x': 123.5, 'y': -87.25}
        for tool in ('robot_goal', 'robot_set_final', 'robot_append_final', 'robot_add_waypoint'):
            with self.subTest(tool=tool):
                runtime, fake = self.runtime()
                args = {'request_id': 'far', 'reason': 'offline test', **target}
                if tool != 'robot_goal':
                    args['waypoint_id'] = 'far'
                if tool == 'robot_set_final':
                    args['clear_intermediates'] = False
                reply, _ = await runtime.call(tool, args)
                self.assertTrue(reply['accepted'], reply)
                self.assertEqual(reply['target'], target)
                self.assertEqual(len(fake.calls), 1)
                self.assertEqual({key: fake.calls[0][key] for key in ('x', 'y')}, target)
                self.assertEqual(fake.calls[0]['archive_context']['tool'], tool)

    async def test_restored_map_image_token_cannot_reenable_pixel_tools(self):
        runtime, fake = self.runtime()
        runtime.tokens['old-map'] = {'view': 'fused', 'snapshot_id': 'old-frame',
            'geometry': copy.deepcopy(GEOMETRY), 'owner': runtime.owner,
            'map_session_id': 'map-1', 'control_epoch': 3}
        restored = RobotRuntime(request=fake.request, saved=runtime.export())
        for tool, extra in [('robot_goal_pixel', {}), ('robot_set_final', {'waypoint_id': 'F', 'clear_intermediates': False}),
                            ('robot_append_final', {'waypoint_id': 'G'}), ('robot_add_waypoint', {'waypoint_id': 'A'})]:
            reply, images = await restored.call(tool, {'request_id': tool, 'reason': 'disabled',
                'observation_token': 'old-map', 'u': 80, 'v': 70, **extra})
            self.assertFalse(reply['ok'], reply)
            self.assertEqual(images, [])
        self.assertEqual(fake.calls, [])


    def test_native_grid_pixels_map_to_cell_centers_including_last_row_and_column(self):
        binding = {'view': 'fused', 'snapshot_id': 'grid-frame', 'geometry': {
            'xmin': -24.95, 'xmax': 25.45, 'ymin': 4.05, 'ymax': 54.45,
            'pixels_per_metre': 10, 'plot_rect': [0, 0, 504, 504]}}
        for pixel, expected in [((0, 0), (-24.95, 54.45)),
                                ((504, 504), (25.45, 4.05)),
                                ((1, 503), (-24.85, 4.15))]:
            with self.subTest(pixel=pixel):
                actual = RobotRuntime.pixel(binding, *pixel)
                self.assertAlmostEqual(actual[0], expected[0])
                self.assertAlmostEqual(actual[1], expected[1])
        for pixel in [(-1, 0), (505, 504), (504, 505)]:
            with self.assertRaisesRegex(ValueError, 'pixel_outside_map'):
                RobotRuntime.pixel(binding, *pixel)

    async def test_disabled_sources_reject_entire_batch_before_any_bridge_read(self):
        for backend in ('lidar', 'direct'):
            runtime, fake = self.runtime(backend)
            for source in ('map_grid', 'map_local', 'map_overview', 'gps'):
                for sources in ([source], ['phone', source]):
                    result, images = await runtime.call('robot_observe', {'sources': sources, 'include_state': True})
                    self.assertFalse(result['ok'])
                    self.assertEqual(images, [])
            self.assertEqual(fake.calls, [])
            self.assertEqual(runtime.tokens, {})

    async def test_fused_map_returns_same_frame_state_and_original_png_without_extra_state_read(self):
        runtime, fake = self.runtime()
        fake.state.update(pose={'x': 4., 'y': -3., 'yaw': .5}, pose_stamp_ns=123,
                          source_stamps_ns={'/esdf_map': 120, '/dynamic_obstacles': 122},
                          layer_legend={'obstacles': 'orange', 'selection_guidance': 'old pixel policy'},
                          full_image_base64='backend-only full image', jpeg_base64='old image payload',
                          robot_pixel={'u': 999, 'v': 999})
        robot_pixel = {'u': 60, 'v': 70, 'yaw': .5}
        original_request = fake.request

        def request(payload, timeout_ms=0):
            data = original_request(payload, timeout_ms)
            if isinstance(payload, dict) and payload['op'] == 'observe_lidar':
                data['views']['fused']['robot_pixel'] = copy.deepcopy(robot_pixel)
            return data

        runtime.request = request
        result, images = await runtime.call('robot_observe', {'sources': ['map_fused'], 'include_state': True})
        self.assertTrue(result['ok'], result)
        observed = result['observations'][0]
        self.assertEqual(images, [{'data': fake.image, 'mime_type': 'image/png', 'source': 'map_fused'}])
        self.assertEqual(observed['image_indices'], [0])
        self.assertEqual(observed['snapshot_id'], 'snap-1')
        self.assertEqual(observed['geometry'], GEOMETRY)
        self.assertEqual(observed['robot_pixel'], robot_pixel)
        for key in ('image_base64', 'full_image_base64', 'jpeg_base64'):
            self.assertNotIn(key, observed)
        self.assertEqual(observed['source_stamps_ns'], fake.state['source_stamps_ns'])
        self.assertEqual(observed['layer_legend'], {'obstacles': 'orange'})
        self.assertEqual(result['robot']['state']['pose'], fake.state['pose'])
        self.assertEqual(result['robot']['observation_token'], observed['observation_token'])
        binding = runtime.tokens[observed['observation_token']]
        self.assertEqual(binding['snapshot_id'], 'snap-1')
        self.assertEqual(binding['geometry'], {**GEOMETRY, 'robot_pixel': robot_pixel})
        self.assertEqual([p['op'] for p in fake.calls], ['observe_lidar', 'archive_information'])
        self.assertEqual(fake.calls[0], {'op': 'observe_lidar', 'include_image': True, 'view': 'fused'})
        archived = fake.calls[1]
        self.assertEqual(archived['images'][0]['data'], fake.image)
        self.assertEqual(archived['images'][0]['source'], 'map_fused')
        self.assertEqual(archived['result']['observations'][0]['snapshot_id'], 'snap-1')
        self.assertEqual(fake.motions(), [])

    async def test_fused_map_is_lidar_only_and_stale_images_do_not_create_tokens(self):
        runtime, fake = self.runtime('direct')
        result, images = await runtime.call('robot_observe', {'sources': ['map_fused']})
        self.assertFalse(result['ok'])
        self.assertEqual(result['observations'][0]['error'], 'requires_lidar_backend')
        self.assertEqual(images, [])
        self.assertEqual(fake.calls, [])
        for state in ({'ok': False, 'fresh': False}, {'ok': True, 'fresh': False}):
            runtime, fake = self.runtime()
            fake.state.update(state)
            result, images = await runtime.call('robot_observe', {'sources': ['map_fused']})
            self.assertEqual(images, [])
            self.assertIsNone(result['observations'][0]['observation_token'])
            self.assertEqual(runtime.tokens, {})
            self.assertEqual([p['op'] for p in fake.calls], ['observe_lidar'])

    async def test_disabled_sources_also_reject_direct_observation_calls(self):
        runtime, fake = self.runtime()
        for source in ('map_grid', 'map_local', 'map_overview', 'gps'):
            result, images = await runtime.observation(source)
            self.assertEqual(result['error'], 'source_temporarily_unavailable')
            self.assertEqual(images, [])
        self.assertEqual(fake.calls, [])


    async def test_status_keeps_navigation_quality_without_image_reads(self):
        runtime, fake = self.runtime()
        fake.state.update(source_ages_s={'/dynamic_obstacles': .1}, pose={'x': 2, 'y': 3, 'yaw': 1},
                          layer_legend={'selection_guidance': 'old image instructions'})
        result, images = await runtime.call('robot_status', {})
        self.assertEqual(result['state']['pose'], fake.state['pose'])
        self.assertEqual(result['state']['source_ages_s'], fake.state['source_ages_s'])
        self.assertNotIn('layer_legend', result['state'])
        self.assertEqual(images, [])
        self.assertEqual(fake.calls, [{'op': 'lidar_state'}])

    async def test_status_reports_stale_state_without_falling_back_to_images(self):
        runtime, fake = self.runtime()
        fake.state['fresh'] = False
        observed, images = await runtime.call('robot_status', {})
        self.assertFalse(observed['state']['fresh'])
        self.assertEqual(images, [])
        self.assertEqual(fake.calls, [{'op': 'lidar_state'}])

    async def test_schema_rejects_unknown_fields_nonfinite_bool_axes_and_backend(self):
        runtime, fake = self.runtime('direct')
        args = await self.args(runtime, 'robot_move')
        for changes in [{'segments': [{'forward_m': True}]}, {'segments': [{'forward_m': float('nan')}]},
                        {'segments': []}, {'segments': [{}]}, {'segments': [{'forward_m': 1, 'lx': .5}]},
                        {'segments': [{'turn_deg': 10}] * 4}, {'segments': [{'forward_m': 0}]},
                        {'segments': [{'forward_m': 1}, {'turn_deg': 30}]}, {'extra': 1}]:
            result, _ = await runtime.call('robot_move', {**args, **changes})
            self.assertFalse(result['ok'])
        result, _ = await runtime.call('robot_goal', await self.args(runtime))
        self.assertEqual(result['error'], 'backend_mismatch')
        self.assertEqual(fake.motions(), [])

    async def test_reads_really_run_concurrently_and_return_status_with_photo(self):
        barrier = threading.Barrier(3)
        fake = Backend()
        original = fake.request
        def request(payload, timeout_ms):
            barrier.wait(timeout=2)
            return original(payload, timeout_ms)
        runtime = RobotRuntime('lidar', request=request)
        result, images = await runtime.call('robot_observe', {'sources': ['phone', 'color']})
        self.assertTrue(result['ok'])
        self.assertEqual(len(images), 2)
        self.assertTrue(result['robot']['observation_token'])

    async def test_repeated_photo_does_not_repeat_state_rpc_unless_requested(self):
        runtime, fake = self.runtime()
        await runtime.call('robot_observe', {'sources': ['phone']})
        second, _ = await runtime.call('robot_observe', {'sources': ['phone']})
        self.assertNotIn('robot', second)
        self.assertEqual(sum(isinstance(p, dict) and p['op'] == 'lidar_state' for p in fake.calls), 1)
        await runtime.call('robot_observe', {'sources': ['phone'], 'include_state': True})
        self.assertEqual(sum(isinstance(p, dict) and p['op'] == 'lidar_state' for p in fake.calls), 2)

    async def test_phone_navigation_views_are_image_observations_not_lidar_pixel_targets(self):
        for source in ('route_map', 'route_screen'):
            with self.subTest(source=source):
                runtime, fake = self.runtime()
                metadata = {'ok': True, 'fresh': True, 'map_ready': True, 'source': source,
                            'age_ms': 20, 'width': 200, 'height': 100, 'coordinate_system': 'gcj02',
                            'session_id': 'phone-session', 'reference_only': True}
                frame = {'data': fake.image, 'mime_type': 'image/png', 'source': source}
                reader = SimpleNamespace(read=AsyncMock(return_value=(metadata, [frame])))
                setattr(runtime, source, reader)
                observed, images = await runtime.call('robot_observe', {'sources': [source]})
                self.assertTrue(observed['ok'])
                self.assertEqual(observed['observations'][0]['image_indices'], [0])
                self.assertEqual(images, [frame])
                self.assertNotIn('observation_token', observed['observations'][0])
                token = observed['robot']['observation_token']
                rejected, _ = await runtime.call('robot_goal_pixel', {
                    'request_id': 'phone-map-pixel', 'observation_token': token,
                    'reason': 'phone view is geographic context', 'u': 80, 'v': 70})
                self.assertEqual(rejected['error'], 'unknown_tool')
                self.assertEqual(fake.motions(), [])
                await runtime.call('robot_observe', {'sources': [source]})
                self.assertEqual(reader.read.await_count, 2)
                self.assertEqual([p['op'] for p in fake.calls],
                                 ['lidar_state', 'archive_information', 'archive_information'])
                self.assertEqual([p['tool'] for p in fake.calls[1:]],
                                 ['robot_observe', 'robot_observe'])

    async def test_phone_route_text_map_and_screen_share_observation_with_correct_image_indices(self):
        runtime, fake = self.runtime('direct')
        original = fake.request
        guidance = {'ok': True, 'fresh': True, 'state': 'navigating',
                    'navigation': {'instruction': '沿道路前行', 'remaining_distance_m': 100}}

        def request(payload, timeout_ms):
            if payload == 'phone_navigation':
                fake.calls.append(payload)
                return copy.deepcopy(guidance)
            return original(payload, timeout_ms)

        runtime.request = request
        frame = {'data': fake.image, 'mime_type': 'image/png', 'source': 'route_map'}
        screen = {'data': fake.image, 'mime_type': 'image/png', 'source': 'route_screen'}
        runtime.route_map = SimpleNamespace(read=AsyncMock(return_value=(
            {'ok': True, 'fresh': True, 'source': 'route_map'}, [frame])))
        runtime.route_screen = SimpleNamespace(read=AsyncMock(return_value=(
            {'ok': True, 'fresh': True, 'source': 'route_screen'}, [screen])))
        observed, images = await runtime.call('robot_observe', {'sources': ['route', 'route_map', 'route_screen']})
        self.assertTrue(observed['ok'])
        text, map_info, screen_info = observed['observations']
        self.assertEqual(text['navigation']['instruction'], '沿道路前行')
        self.assertEqual(text['image_indices'], [])
        self.assertEqual(map_info['image_indices'], [0])
        self.assertEqual(screen_info['image_indices'], [1])
        self.assertEqual(images, [frame, screen])
        self.assertEqual(fake.motions(), [])

    async def test_unavailable_phone_route_map_returns_status_without_images(self):
        runtime, fake = self.runtime()
        runtime.route_map = SimpleNamespace(read=AsyncMock(return_value=(
            {'ok': False, 'fresh': False, 'source': 'route_map', 'error': 'map_unavailable'}, [])))
        observed, images = await runtime.call('robot_observe', {'sources': ['route_map']})
        self.assertFalse(observed['ok'])
        self.assertEqual(observed['observations'][0]['error'], 'map_unavailable')
        self.assertEqual(observed['observations'][0]['image_indices'], [])
        self.assertEqual(images, [])
        self.assertEqual(fake.motions(), [])

    async def test_camera_request_cannot_be_overwritten_while_binding_yields(self):
        runtime, fake = self.runtime()
        args = await self.args(runtime)
        old_check = runtime.check_binding
        async def check(token):
            binding = await old_check(token)
            runtime.records['one'] = {'signature': 'camera signature', 'owner': runtime.owner,
                                      'backend': 'camera', 'receipt': {'ok': True}}
            return binding
        runtime.check_binding = check
        reply, _ = await runtime.call('robot_goal', args)
        self.assertEqual(reply['error'], 'request_id_conflict')
        self.assertEqual(runtime.records['one']['backend'], 'camera')
        self.assertEqual(fake.motions(), [])

    async def test_stop_and_close_are_scoped_and_noop_without_dispatch(self):
        runtime, fake = self.runtime()
        await runtime.status()
        await runtime.close()
        self.assertTrue(runtime.tokens)
        self.assertFalse(any(isinstance(p, dict) and 'cancel' in p['op'] for p in fake.calls))
        args = await self.args(runtime)
        await runtime.call('robot_goal', args)
        owner = runtime.owner
        await runtime.close()
        self.assertEqual(fake.calls[-1]['owner_id'], owner)
        self.assertEqual(fake.calls[-1]['op'], 'cancel_lidar_goal')


if __name__ == '__main__':
    unittest.main()
