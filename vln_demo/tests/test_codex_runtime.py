"""No hardware: contract, receipt recovery, snapshot geometry and concurrency."""
import asyncio
import base64
import copy
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.lidar_fused import SELECTION_GUIDANCE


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
        self.receipts = {}
        self.image = base64.b64encode(b'original png bytes').decode()

    def request(self, payload, timeout_ms=0):
        self.calls.append(copy.deepcopy(payload))
        if isinstance(payload, str):
            if payload == 'snapshot':
                return {'ok': True, 'sensors': {'phone': {'age_ms': 20}}}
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
        if op in {'set_lidar_goal', 'manage_lidar_queue', 'manage_lidar_queue_v2', 'direct_step'}:
            key = 'bridge_session_id' if op == 'direct_step' else 'map_session_id'
            if op == 'direct_step' and (payload.get(key) != self.state[key] or payload['control_epoch'] != self.state['control_epoch']):
                return {'ok': False, 'accepted': False, 'error': 'control_changed'}
            if self.state.get('manual_latched') or self.state.get('operator_paused') or (op == 'direct_step' and not self.state.get('ready')):
                return {'ok': False, 'accepted': False, 'error': 'navigation_not_ready'}
            rid = payload.get('goal_id', payload.get('request_id'))
            reply = {'ok': not self.unknown, 'accepted': not self.unknown, 'status': 'executing',
                     'command_outcome_unknown': self.unknown}
            self.receipts[rid] = reply
            if self.lose_receipt:
                return {'ok': False, 'error': 'bridge_unavailable', 'transport_unknown': True}
            return reply
        if op in {'query_lidar_goal', 'direct_query'}:
            rid = payload.get('goal_id', payload.get('request_id'))
            return {**self.receipts.get(rid, {}), 'found': rid in self.receipts}
        if op in {'cancel_lidar_goal', 'direct_cancel'}:
            return {'ok': True, 'cancelled': True}
        return {'ok': False, 'error': 'unexpected_request'}

    def motions(self):
        return [x for x in self.calls if isinstance(x, dict) and x['op'] in {
            'set_lidar_goal', 'manage_lidar_queue', 'manage_lidar_queue_v2', 'direct_step'}]


class RuntimeTests(unittest.IsolatedAsyncioTestCase):
    def runtime(self, backend='lidar', **kw):
        fake = Backend(backend)
        runtime = RobotRuntime(backend, request=fake.request, **kw)
        return runtime, fake

    async def args(self, runtime, name='robot_goal', rid='one'):
        token = (await runtime.status())['observation_token']
        return {'request_id': rid, 'observation_token': token, 'reason': 'test',
                **({'lx': 0, 'ly': .3, 'rx': 0, 'duration_s': .2} if name == 'robot_move' else {'x': 2, 'y': 1})}

    async def test_compact_state_has_no_image_or_phone_fallback(self):
        runtime, fake = self.runtime()
        data, images = await runtime.call('robot_status', {})
        self.assertTrue(data['ok'])
        self.assertTrue(data['observation_token'])
        self.assertEqual(images, [])
        self.assertEqual(fake.calls, [{'op': 'lidar_state'}])
        self.assertLess(len(str(data)), 1000)

    async def test_acceptance_does_not_wait_for_completion_and_same_id_never_resends(self):
        runtime, fake = self.runtime('direct')
        args = await self.args(runtime, 'robot_move')
        first, _ = await runtime.call('robot_move', args)
        self.assertTrue(first['accepted'])
        self.assertEqual(first['status'], 'executing')
        self.assertFalse(first['waited_for_arrival'])
        second, _ = await runtime.call('robot_move', args)
        self.assertTrue(second['replayed'])
        conflict, _ = await runtime.call('robot_move', {**args, 'ly': .4})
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

    async def test_stop_preserves_lidar_pixel_geometry_and_direct_binding_stays_required(self):
        runtime, fake = self.runtime()
        observed, _ = await runtime.call('robot_observe', {'sources': ['map_fused']})
        token = observed['observations'][0]['observation_token']
        pixel = {'request_id': 'first', 'observation_token': token, 'reason': 'test', 'u': 80, 'v': 70}
        self.assertTrue((await runtime.call('robot_goal_pixel', pixel))[0]['accepted'])
        self.assertTrue((await runtime.call('robot_stop', {'reason': 'stop'}))[0]['ok'])
        fake.state.update(map_session_id='other', control_epoch=999, ready=False)
        self.assertTrue((await runtime.call('robot_goal_pixel', {**pixel, 'request_id': 'after'}))[0]['accepted'])
        for bad in ({}, {'observation_token': 'missing'}):
            args = {**pixel, 'request_id': 'bad-' + str(len(bad))}
            args.pop('observation_token')
            args.update(bad)
            self.assertFalse((await runtime.call('robot_goal_pixel', args))[0]['ok'])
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

    async def test_pixel_geometry_does_not_require_identity_metadata(self):
        runtime, fake = self.runtime()
        fake.state['map_session_id'] = None
        fake.state['control_epoch'] = None
        observed, _ = await runtime.call('robot_observe', {'sources': ['map_fused']})
        token = observed['observations'][0]['observation_token']
        self.assertTrue(token)
        self.assertTrue((await runtime.call('robot_goal_pixel', {
            'request_id': 'geometry-only', 'reason': 'test', 'observation_token': token,
            'u': 80, 'v': 70}))[0]['accepted'])
        self.assertEqual(fake.motions()[0]['map_session_id'], '')
        self.assertEqual(fake.motions()[0]['control_epoch'], 0)

    async def test_map_pixels_use_original_geometry_and_image_bytes(self):
        runtime, fake = self.runtime()
        observed, images = await runtime.call('robot_observe', {'sources': ['map_fused']})
        token = observed['observations'][0]['observation_token']
        self.assertEqual(images[0]['data'], fake.image)
        self.assertEqual(observed['observations'][0]['layer_legend']['selection_guidance'], SELECTION_GUIDANCE)
        self.assertEqual([p['op'] for p in fake.calls], ['observe_lidar', 'archive_information'])
        fake.state['pose'] = {'x': 100, 'y': 100}
        result, _ = await runtime.call('robot_goal_pixel', {'request_id': 'pixel', 'observation_token': token,
                                                           'reason': 'test', 'u': 80, 'v': 70})
        self.assertTrue(result['accepted'])
        self.assertEqual(fake.motions()[0]['x'], 1)
        self.assertEqual(fake.motions()[0]['y'], 1)
        self.assertEqual(result['snapshot_id'], 'snap-1')

    async def test_metric_goals_outside_picture_keep_coordinates_and_archive_binding(self):
        # The picture's extent governs pixel conversion, not metric route
        # selection. Each point tool must preserve the same off-image target.
        target = {'x': 123.5, 'y': -87.25}
        for tool in ('robot_goal', 'robot_set_final', 'robot_append_final', 'robot_add_waypoint'):
            with self.subTest(tool=tool):
                runtime, fake = self.runtime()
                observed, _ = await runtime.call('robot_observe', {'sources': ['map_fused']})
                source = observed['observations'][0]
                args = {'request_id': 'outside-picture', 'reason': 'offline test', **target}
                if tool != 'robot_goal':
                    args['waypoint_id'] = 'outside-picture'
                if tool == 'robot_set_final':
                    args['clear_intermediates'] = False
                reply, _ = await runtime.call(tool, args)
                self.assertTrue(reply['accepted'], reply)
                self.assertEqual(reply['target'], target)
                sent = fake.motions()
                self.assertEqual(len(sent), 1)
                self.assertEqual({key: sent[0][key] for key in ('x', 'y')}, target)
                self.assertEqual(sent[0]['archive_context']['source_snapshot_id'], source['snapshot_id'])
                self.assertEqual(sent[0]['archive_context']['tool'], tool)
                self.assertEqual([call['op'] for call in fake.calls], [
                    'observe_lidar', 'archive_information', sent[0]['op']])

    async def test_adaptive_view_exposes_only_needed_geometry_and_converts_pixels_once(self):
        runtime, fake = self.runtime()
        geometry = {'width': 301, 'height': 301, 'plot_rect': [0, 0, 300, 300],
                    'xmin': 10.05, 'xmax': 40.05, 'ymin': -20.05, 'ymax': 9.95,
                    'pixels_per_metre': 10, 'resolution_m': .1,
                    'view_shape': 'rectangle', 'crop_applied': True, 'resampling_applied': False,
                    'source_geometry': {'width': 1500, 'height': 1500},
                    'obstacles_input_points': 5000,
                    'view_transform': {'mode': 'uniform_border_crop', 'source_size_px': [1500, 1500],
                                       'crop_rect_px': [850, 650, 1151, 951],
                                       'scale_x': 1.0, 'scale_y': 1.0, 'padding_m': 3,
                                       'pixel_to_source': 'u_source=u+850; v_source=v+650'}}
        original = copy.deepcopy(geometry)
        def request(payload, timeout_ms):
            result = fake.request(payload, timeout_ms)
            if isinstance(payload, dict) and payload.get('op') == 'observe_lidar':
                result['views'] = {'fused': copy.deepcopy(geometry)}
            return result
        runtime.request = request
        observed, images = await runtime.call('robot_observe', {'sources': ['map_fused']})
        current = observed['observations'][0]
        projected = current['geometry']
        self.assertEqual(images[0]['data'], fake.image)
        self.assertNotIn('source_geometry', projected)
        self.assertNotIn('obstacles_input_points', projected)
        self.assertNotIn('padding_m', projected['view_transform'])
        self.assertNotIn('pixel_to_source', projected['view_transform'])
        self.assertEqual(projected['view_transform']['crop_rect_px'], [850, 650, 1151, 951])
        token = current['observation_token']
        self.assertEqual(runtime.tokens[token]['geometry'], original)
        # A later viewport must not alter the old image's coordinate binding.
        geometry['xmin'] = -50
        geometry['ymax'] = 70
        accepted, _ = await runtime.call('robot_goal_pixel', {
            'request_id': 'cropped-view', 'observation_token': token,
            'reason': 'offline test', 'u': 80, 'v': 100})
        self.assertTrue(accepted['accepted'])
        self.assertAlmostEqual(fake.motions()[0]['x'], 18.05)
        self.assertAlmostEqual(fake.motions()[0]['y'], -.05)

    async def test_map_margin_and_status_tokens_rejected(self):
        for u, v in [(0, 0), (19, 30), (121, 80), (60, 131)]:
            runtime, fake = self.runtime()
            observed, _ = await runtime.call('robot_observe', {'sources': ['map_fused']})
            token = observed['observations'][0]['observation_token']
            result, _ = await runtime.call('robot_goal_pixel', {'request_id': 'p', 'observation_token': token,
                                                               'reason': 'test', 'u': u, 'v': v})
            self.assertFalse(result['ok'])
            self.assertEqual(fake.motions(), [])
        runtime, fake = self.runtime()
        token = (await runtime.status())['observation_token']
        result, _ = await runtime.call('robot_goal_pixel', {'request_id': 'p', 'observation_token': token,
                                                           'reason': 'test', 'u': 80, 'v': 70})
        self.assertIn('map_image_token_required', result['error'])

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

    async def test_removed_map_sources_are_rejected_without_any_bridge_read(self):
        runtime, fake = self.runtime()
        for source in ('map_local', 'map_overview'):
            result, images = await runtime.call('robot_observe', {'sources': [source]})
            self.assertFalse(result['ok'])
            self.assertEqual(images, [])
        self.assertEqual(fake.calls, [])

    async def test_grid_is_temporarily_disabled_without_reads_images_or_tokens(self):
        runtime, fake = self.runtime()
        for include_state in (False, True):
            result, images = await runtime.call('robot_observe', {
                'sources': ['map_grid'], 'include_state': include_state})
            self.assertFalse(result['ok'])
            self.assertEqual(result['observations'][0]['error'], 'source_temporarily_unavailable')
            self.assertEqual(result['observations'][0]['replacement'], 'map_fused')
            self.assertIsNone(result['observations'][0]['observation_token'])
            self.assertEqual(images, [])
        self.assertEqual(fake.calls, [])
        self.assertEqual(runtime.tokens, {})

    async def test_saved_grid_pixel_token_cannot_dispatch_motion(self):
        runtime, fake = self.runtime()
        runtime.tokens['old-grid'] = {'view': 'grid', 'snapshot_id': 'old-grid-frame',
                                     'geometry': copy.deepcopy(GEOMETRY), 'owner': runtime.owner,
                                     'map_session_id': 'map-1', 'control_epoch': 1}
        result, _ = await runtime.call('robot_goal_pixel', {
            'request_id': 'old-grid-motion', 'observation_token': 'old-grid',
            'reason': 'must not use disabled source', 'u': 80, 'v': 70})
        self.assertFalse(result['ok'])
        self.assertIn('map_image_token_required', result['error'])
        self.assertEqual(fake.motions(), [])

    async def test_fused_observation_keeps_layer_times_and_semantics(self):
        runtime, fake = self.runtime()
        metadata = {'source_topics': ['/esdf_map', '/dynamic_obstacles'],
                    'source_stamps_ns': {'/esdf_map': 123, '/dynamic_obstacles': 456},
                    'source_ages_s': {'/esdf_map': 8.0, '/dynamic_obstacles': 0.1},
                    'source_received_ages_s': {'/esdf_map': 7.9, '/dynamic_obstacles': 0.05},
                    'source_skew_s': 7.9,
                    'synchronized': False, 'esdf_snapshot_reused': True,
                    'freshness_basis': 'live navigation and obstacles; reusable session ESDF',
                    'layer_legend': {'esdf': 'distance field', 'obstacles': '#e65100'}}
        fake.state.update(copy.deepcopy(metadata))
        result, images = await runtime.call('robot_observe', {'sources': ['map_fused']})
        self.assertTrue(result['ok'])
        self.assertEqual(images[0]['data'], fake.image)
        expected_metadata = copy.deepcopy(metadata)
        expected_metadata['layer_legend']['selection_guidance'] = SELECTION_GUIDANCE
        for key, expected in expected_metadata.items():
            self.assertEqual(result['observations'][0][key], expected)
        self.assertEqual(fake.calls[0], {'op': 'observe_lidar', 'include_image': True, 'view': 'fused'})

    async def test_snapshot_age_is_reported_without_redundant_gate_and_missing_map_has_no_token(self):
        runtime, fake = self.runtime()
        fake.state['fresh'] = False
        observed, _ = await runtime.call('robot_observe', {'sources': ['map_fused']})
        self.assertFalse(observed['observations'][0]['fresh'])
        self.assertIsNotNone(observed['observations'][0]['observation_token'])
        fake.state['fresh'] = True
        fake.image = None
        observed, _ = await runtime.call('robot_observe', {'sources': ['map_fused']})
        self.assertIsNone(observed['observations'][0]['observation_token'])

    async def test_schema_rejects_unknown_fields_nonfinite_bool_axes_and_backend(self):
        runtime, fake = self.runtime('direct')
        args = await self.args(runtime, 'robot_move')
        for changes in [{'lx': True}, {'lx': float('nan')}, {'duration_s': 6}, {'duration_s': .01}, {'extra': 1}]:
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
                self.assertIn('map_image_token_required', rejected['error'])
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
