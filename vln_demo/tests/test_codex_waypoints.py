"""Queue tools preserve image geometry, coordinates and durable request receipts."""
import copy
import math
import unittest

from agent_harness.codex_runtime import RobotRuntime
from test_codex_runtime import Backend


class WaypointToolTests(unittest.IsolatedAsyncioTestCase):
    async def setup_runtime(self, backend='lidar', **kwargs):
        fake = Backend()
        runtime = RobotRuntime(backend, request=fake.request, **kwargs)
        observed, _ = await runtime.call('robot_observe', {'sources': ['map_local']}) if backend == 'lidar' else (None, None)
        token = (observed['observations'][0]['observation_token'] if observed else
                 (await runtime.status())['observation_token'])
        binding = {'request_id': 'edit', 'observation_token': token, 'reason': 'ordered task route'}
        return runtime, fake, binding

    async def test_map_point_edits_carry_metadata_without_preflight(self):
        for name, operation, options in [('robot_set_final', 2, {'clear_intermediates': True}),
                                         ('robot_set_final', 2, {'clear_intermediates': False}),
                                         ('robot_append_final', 5, {}),
                                         ('robot_add_waypoint', 1, {})]:
            runtime, fake, args = await self.setup_runtime()
            result, images = await runtime.call(name, {**args, 'waypoint_id': 'door',
                                                       'x': 12, 'y': -3, 'yaw_deg': 90, **options})
            self.assertTrue(result['accepted'], result)
            self.assertFalse(result['waited_for_arrival'])
            self.assertEqual(images, [])
            self.assertEqual([p['op'] for p in fake.calls],
                             ['observe_lidar', 'archive_information', 'manage_lidar_queue_v2'])
            wire = fake.calls[-1]
            self.assertEqual(wire['op'], 'manage_lidar_queue_v2')
            self.assertEqual(wire['operation'], operation)
            self.assertEqual(wire['waypoint_id'], 'door')
            self.assertEqual(wire['map_session_id'], 'map-1')
            self.assertEqual(wire['control_epoch'], 3)
            self.assertEqual((wire['x'], wire['y']), (12.0, -3.0))
            self.assertAlmostEqual(wire['yaw'], math.pi / 2)
            self.assertTrue(wire['has_yaw'])
            if name == 'robot_set_final':
                self.assertIs(wire['clear_intermediates'], options['clear_intermediates'])
            else:
                self.assertNotIn('clear_intermediates', wire)

    async def test_final_requires_an_explicit_boolean_route_choice_before_dispatch(self):
        invalid_options = [{}, {'clear_intermediates': None}, {'clear_intermediates': 'false'},
                           {'clear_intermediates': 0}, {'clear_intermediates': 1}]
        for options in invalid_options:
            with self.subTest(options=options):
                runtime, fake, args = await self.setup_runtime()
                reply, _ = await runtime.call('robot_set_final', {
                    **args, 'waypoint_id': 'D', 'x': 4, 'y': 2, **options})
                self.assertFalse(reply['ok'], reply)
                self.assertEqual(fake.motions(), [])
                self.assertEqual(runtime.records, {})

    async def test_final_route_choice_is_part_of_request_identity_and_false_is_replayed(self):
        runtime, fake, args = await self.setup_runtime()
        args.update(waypoint_id='D', x=4, y=2, clear_intermediates=False)
        first, _ = await runtime.call('robot_set_final', args)
        replay, _ = await runtime.call('robot_set_final', args)
        self.assertTrue(first['accepted'], first)
        self.assertTrue(replay['replayed'])
        self.assertIs(fake.calls[-1]['clear_intermediates'], False)
        conflict, _ = await runtime.call('robot_set_final', {**args, 'clear_intermediates': True})
        self.assertEqual(conflict['error'], 'request_id_conflict')
        self.assertEqual(len(fake.motions()), 1)

    async def test_final_keep_route_choice_uses_the_original_pixel_geometry(self):
        runtime, fake, args = await self.setup_runtime()
        reply, _ = await runtime.call('robot_set_final', {
            **args, 'waypoint_id': 'D', 'u': 80, 'v': 70, 'clear_intermediates': False})
        self.assertTrue(reply['accepted'], reply)
        self.assertEqual((fake.calls[-1]['x'], fake.calls[-1]['y']), (1., 1.))
        self.assertIs(fake.calls[-1]['clear_intermediates'], False)
        self.assertEqual(reply['snapshot_id'], 'snap-1')

    async def test_old_bridge_rejects_choice_protocol_without_falling_back_to_clearing(self):
        runtime, fake, args = await self.setup_runtime()
        calls = []

        def old_bridge(payload, timeout_ms):
            calls.append(copy.deepcopy(payload))
            if payload['op'] == 'manage_lidar_queue_v2':
                return {'ok': False, 'error': 'unknown request'}
            return fake.request(payload, timeout_ms)

        runtime.request = old_bridge
        reply, _ = await runtime.call('robot_set_final', {
            **args, 'waypoint_id': 'D', 'x': 4, 'y': 2, 'clear_intermediates': False})
        self.assertEqual(reply['error'], 'navigation_queue_choice_unsupported')
        self.assertFalse(reply['accepted'])
        self.assertFalse(reply['dispatched'])
        self.assertFalse(reply['command_outcome_unknown'])
        self.assertEqual([call['op'] for call in calls], ['manage_lidar_queue_v2'])
        self.assertEqual(fake.motions(), [])

    async def test_insertion_pixels_use_original_lidar_geometry(self):
        runtime, fake, args = await self.setup_runtime()
        result, _ = await runtime.call('robot_add_waypoint', {
            **args, 'waypoint_id': 'X', 'before_id': 'B', 'u': 80, 'v': 70})
        self.assertTrue(result['accepted'], result)
        wire = fake.calls[-1]
        self.assertEqual((wire['x'], wire['y']), (1.0, 1.0))
        self.assertEqual(wire['before_id'], 'B')
        self.assertEqual(result['snapshot_id'], 'snap-1')
        rejected, _ = await runtime.call('robot_add_waypoint', {
            **args, 'request_id': 'outside', 'waypoint_id': 'outside', 'u': 20, 'v': 30})
        self.assertIn('pixel_outside_local_circle', rejected['error'])
        self.assertEqual(len(fake.motions()), 1)

    async def test_append_final_preserves_pixel_geometry_and_has_no_replacement_flags(self):
        runtime, fake, args = await self.setup_runtime()
        result, _ = await runtime.call('robot_append_final', {
            **args, 'waypoint_id': 'far-end', 'u': 80, 'v': 70})
        self.assertTrue(result['accepted'], result)
        self.assertEqual(result['snapshot_id'], 'snap-1')
        self.assertEqual(len(fake.motions()), 1)
        sent = fake.motions()[0]
        self.assertEqual((sent['op'], sent['operation']), ('manage_lidar_queue_v2', 5))
        self.assertEqual((sent['x'], sent['y']), (1., 1.))
        self.assertNotIn('clear_intermediates', sent)
        for extra in ({'clear_intermediates': False}, {'before_id': 'old-final'}):
            rejected, _ = await runtime.call('robot_append_final', {
                **args, 'request_id': 'invalid', 'waypoint_id': 'next', 'x': 4, 'y': 2, **extra})
            self.assertFalse(rejected['ok'], rejected)
        self.assertEqual(len(fake.motions()), 1)

    async def test_append_final_replays_one_write_and_conflicting_coordinates_do_not_dispatch(self):
        fake = Backend()
        runtime = RobotRuntime('lidar', request=fake.request)
        args = {'request_id': 'append', 'reason': 'continue past old final',
                'waypoint_id': 'new-final', 'x': 40, 'y': 8}
        first, _ = await runtime.call('robot_append_final', args)
        replay, _ = await runtime.call('robot_append_final', args)
        conflict, _ = await runtime.call('robot_append_final', {**args, 'x': 41})
        self.assertTrue(first['accepted'], first)
        self.assertTrue(replay['replayed'])
        self.assertEqual(conflict['error'], 'request_id_conflict')
        self.assertEqual(len(fake.calls), 1, 'metric append needs neither an observation nor a second write')
        self.assertEqual(fake.calls[0]['operation'], 5)

    async def test_unsupported_append_is_rejected_without_fallback_or_unknown_outcome(self):
        for error in ('unknown request', 'unknown_navigation_operation', 'unknown_operation',
                      'navigation_queue_choice_unsupported'):
            with self.subTest(error=error):
                sent = []
                def old_endpoint(payload, timeout_ms):
                    sent.append(copy.deepcopy(payload))
                    return {'ok': False, 'error': error}
                runtime = RobotRuntime('lidar', request=old_endpoint)
                reply, _ = await runtime.call('robot_append_final', {
                    'request_id': 'append', 'reason': 'extend route', 'waypoint_id': 'next', 'x': 4, 'y': 2})
                self.assertFalse(reply['accepted'])
                self.assertFalse(reply['command_outcome_unknown'])
                self.assertEqual(reply['error'], 'navigation_queue_append_unsupported')
                self.assertEqual(len(sent), 1)
                self.assertEqual((sent[0]['op'], sent[0]['operation']), ('manage_lidar_queue_v2', 5))

    async def test_unknown_append_restores_original_request_and_queries_before_new_write(self):
        fake = Backend()
        fake.lose_receipt = True
        runtime = RobotRuntime('lidar', request=fake.request)
        args = {'request_id': 'append', 'reason': 'extend route',
                'waypoint_id': 'next', 'x': 4, 'y': 2}
        reply, _ = await runtime.call('robot_append_final', args)
        self.assertTrue(reply['command_outcome_unknown'])
        restored = RobotRuntime('lidar', request=fake.request, saved=copy.deepcopy(runtime.export()))
        replay, _ = await restored.call('robot_append_final', args)
        self.assertTrue(replay['replayed'])
        self.assertTrue(replay['command_outcome_unknown'])
        denied, _ = await restored.call('robot_append_final', {**args, 'request_id': 'new'})
        self.assertIn('unresolved_motion', denied['error'])
        query, _ = await restored.call('robot_query', {'request_id': 'append'})
        self.assertTrue(query['found'])
        self.assertFalse(query['command_outcome_unknown'])
        self.assertEqual([call['op'] for call in fake.calls], ['manage_lidar_queue_v2', 'query_lidar_goal'])
        self.assertEqual(fake.calls[-1]['goal_id'], reply['command_id'])

    async def test_coordinate_pair_schema_rejects_partial_mixed_and_boolean_values(self):
        for coords in ({}, {'x': 1}, {'u': 50}, {'x': 1, 'y': 2, 'u': 3, 'v': 4},
                       {'x': True, 'y': 2}, {'x': float('inf'), 'y': 2}):
            runtime, fake, args = await self.setup_runtime()
            rejected, _ = await runtime.call('robot_set_final', {
                **args, 'waypoint_id': 'D', 'clear_intermediates': True, **coords})
            self.assertFalse(rejected['ok'], coords)
            self.assertEqual(fake.motions(), [])

    async def test_remove_ids_is_one_mutation_and_duplicate_request_never_resends(self):
        runtime, fake, args = await self.setup_runtime()
        args['ids'] = ['A', 'C']
        first, _ = await runtime.call('robot_remove_waypoints', args)
        replay, _ = await runtime.call('robot_remove_waypoints', args)
        self.assertTrue(first['accepted'], first)
        self.assertTrue(replay['replayed'])
        self.assertEqual(fake.calls[-1]['operation'], 3)
        self.assertEqual(fake.calls[-1]['ids'], ['A', 'C'])
        self.assertNotIn('x', fake.calls[-1])
        self.assertEqual(len(fake.motions()), 1)
        conflict, _ = await runtime.call('robot_remove_waypoints', {**args, 'ids': ['B']})
        self.assertEqual(conflict['error'], 'request_id_conflict')
        for ids in ([], ['A', 'A'], ['1', '2', '3', '4', '5']):
            rejected, _ = await runtime.call('robot_remove_waypoints', {**args, 'request_id': 'invalid', 'ids': ids})
            self.assertFalse(rejected['ok'])
        self.assertEqual(len(fake.motions()), 1)

    async def test_lost_edit_receipt_restores_and_queries_original_request(self):
        writes = []
        runtime, fake, args = await self.setup_runtime(checkpoint=lambda state: writes.append(copy.deepcopy(state)))
        fake.lose_receipt = True
        args.update(waypoint_id='A', x=2, y=1)
        reply, _ = await runtime.call('robot_add_waypoint', args)
        self.assertTrue(reply['command_outcome_unknown'])
        pending = next(state for state in reversed(writes)
                       if state['records'].get('edit', {}).get('receipt', {}).get('error') == 'receipt_pending')
        recovered = RobotRuntime('lidar', request=fake.request, saved=pending)
        replay, _ = await recovered.call('robot_add_waypoint', args)
        self.assertTrue(replay['command_outcome_unknown'])
        queried, _ = await recovered.call('robot_query', {'request_id': 'edit'})
        self.assertTrue(queried['found'])
        self.assertFalse(queried['command_outcome_unknown'])
        self.assertEqual(fake.calls[-1]['goal_id'], pending['records']['edit']['wire_id'])
        self.assertEqual(len(fake.motions()), 1)

    async def test_receiver_controls_queue_edits_and_direct_backend_cannot_dispatch(self):
        runtime, fake, args = await self.setup_runtime()
        fake.state['control_epoch'] += 1
        rejected, _ = await runtime.call('robot_remove_waypoints', {**args, 'ids': ['A']})
        self.assertTrue(rejected['accepted'])
        fake.state['manual_latched'] = True
        denied, _ = await runtime.call('robot_remove_waypoints', {**args, 'request_id': 'manual', 'ids': ['A']})
        self.assertFalse(denied['accepted'])
        self.assertEqual([item['op'] for item in fake.calls],
                         ['observe_lidar', 'archive_information', 'manage_lidar_queue_v2', 'manage_lidar_queue_v2'])
        runtime, fake, args = await self.setup_runtime('direct')
        rejected, _ = await runtime.call('robot_add_waypoint', {**args, 'waypoint_id': 'A', 'x': 1, 'y': 2})
        self.assertEqual(rejected['error'], 'backend_mismatch')
        self.assertEqual(fake.motions(), [])

    async def test_metric_queue_edits_need_no_observation_but_pixels_need_original_image(self):
        runtime = RobotRuntime('lidar', request=Backend().request)
        edits = [('robot_set_final', {'waypoint_id': 'F', 'clear_intermediates': False, 'x': 5, 'y': 6}),
                 ('robot_append_final', {'waypoint_id': 'G', 'x': 9, 'y': 6}),
                 ('robot_add_waypoint', {'waypoint_id': 'A', 'x': 1, 'y': 2}),
                 ('robot_remove_waypoints', {'ids': ['A']})]
        for index, (name, fields) in enumerate(edits):
            result, _ = await runtime.call(name, {'request_id': str(index), 'reason': 'test', **fields})
            self.assertTrue(result['accepted'], result)
        for name, fields in [('robot_set_final', {'waypoint_id': 'F', 'clear_intermediates': True}),
                             ('robot_append_final', {'waypoint_id': 'G'}),
                             ('robot_add_waypoint', {'waypoint_id': 'A'})]:
            result, _ = await runtime.call(name, {'request_id': 'pixel-' + name, 'reason': 'test', 'u': 70, 'v': 80, **fields})
            self.assertFalse(result['ok'])

    async def test_queue_ids_order_and_layer_metadata_survive_compact_status(self):
        runtime, fake, _ = await self.setup_runtime()
        fake.state['waypoint_queue'] = {'intermediates': [{'id': 'A'}, {'id': 'B'}], 'final': {'id': 'D'}}
        fake.state['planning_bounds_m'] = [-50, 50, -50, 50]
        fake.state['history'] = {'source': '/static_history_obstacles', 'semantics': 'latest_snapshot'}
        fake.state['observation_ages'] = {'history_source_s': 1.2}
        reply, _ = await runtime.call('robot_status', {})
        self.assertEqual(reply['state']['waypoint_queue'], fake.state['waypoint_queue'])
        self.assertEqual(reply['state']['planning_bounds_m'], fake.state['planning_bounds_m'])
        self.assertEqual(reply['state']['history'], fake.state['history'])
        self.assertEqual(reply['state']['observation_ages'], fake.state['observation_ages'])


if __name__ == '__main__':
    unittest.main()
