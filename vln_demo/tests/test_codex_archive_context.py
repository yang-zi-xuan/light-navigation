"""Archive context accompanies one dispatch; it never adds observation calls."""
import copy
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from agent_harness.codex_cli import run
from agent_harness.codex_runtime import RobotRuntime
from test_codex_runtime import Backend


class ArchiveContextTests(unittest.IsolatedAsyncioTestCase):
    async def test_metric_point_tools_attach_task_and_original_request_without_extra_rpc(self):
        cases = [
            ('robot_goal', {}),
            ('robot_set_final', {'waypoint_id': 'library', 'clear_intermediates': False}),
            ('robot_append_final', {'waypoint_id': 'next-library'}),
            ('robot_add_waypoint', {'waypoint_id': 'door', 'before_id': 'library'}),
        ]
        for name, options in cases:
            with self.subTest(tool=name):
                backend = Backend()
                runtime = RobotRuntime(request=backend.request, task_id='walk_to_library')
                reply, images = await runtime.call(name, {
                    'request_id': 'stage_01', 'reason': 'follow the road', 'x': 12, 'y': -4, **options})
                self.assertTrue(reply['accepted'], reply)
                self.assertEqual(images, [])
                self.assertEqual(len(backend.calls), 1)
                sent = backend.calls[0]
                self.assertEqual(sent['archive_context'], {
                    'task_id': 'walk_to_library', 'request_id': 'stage_01', 'tool': name})
                self.assertEqual((sent['x'], sent['y']), (12., -4.))
                self.assertNotEqual(sent.get('goal_id', sent.get('request_id')), 'stage_01')

    async def test_pixel_tools_record_resolved_metric_coordinates_and_original_tool(self):
        for name, options in [
            ('robot_goal_pixel', {}),
            ('robot_set_final', {'waypoint_id': 'final', 'clear_intermediates': True}),
            ('robot_append_final', {'waypoint_id': 'next-final'}),
            ('robot_add_waypoint', {'waypoint_id': 'door'}),
        ]:
            with self.subTest(tool=name):
                backend = Backend()
                runtime = RobotRuntime(request=backend.request, task_id='pixels')
                observed, _ = await runtime.call('robot_observe', {'sources': ['map_fused']})
                reply, _ = await runtime.call(name, {
                    'request_id': 'pixel_01', 'reason': 'door passage', 'u': 80, 'v': 70,
                    'observation_token': observed['observations'][0]['observation_token'], **options})
                self.assertTrue(reply['accepted'], reply)
                self.assertEqual([p['op'] for p in backend.calls[:2]], ['observe_lidar', 'archive_information'])
                self.assertEqual(len(backend.calls), 3)
                sent = backend.calls[-1]
                self.assertEqual((sent['x'], sent['y']), (1., 1.))
                self.assertEqual(sent['archive_context']['tool'], name)
                self.assertEqual(sent['archive_context']['request_id'], 'pixel_01')
                self.assertEqual(sent['archive_context']['source_snapshot_id'], 'snap-1')
                self.assertEqual(sent['archive_context']['map_session_id'], 'map-1')

    async def test_metric_decision_uses_last_read_frame_after_restore_without_another_read(self):
        backend = Backend()
        runtime = RobotRuntime(request=backend.request, task_id='same_picture')
        await runtime.call('robot_observe', {'sources': ['map_fused']})
        await runtime.status()  # A later status token must not hide the image token.
        restored = RobotRuntime(request=backend.request, saved=copy.deepcopy(runtime.export()))
        backend.calls.clear()
        reply, _ = await restored.call('robot_goal', {
            'request_id': 'metric', 'reason': 'road seen in grid', 'x': 2, 'y': 1})
        self.assertTrue(reply['accepted'], reply)
        self.assertEqual([call['op'] for call in backend.calls], ['set_lidar_goal'])
        context = backend.calls[0]['archive_context']
        self.assertEqual(context['source_snapshot_id'], 'snap-1')
        self.assertEqual(context['map_session_id'], 'map-1')
        self.assertEqual(reply['snapshot_id'], 'snap-1')

    async def test_explicit_image_token_keeps_its_frame_after_a_newer_read(self):
        backend = Backend()
        runtime = RobotRuntime(request=backend.request)
        first, _ = await runtime.call('robot_observe', {'sources': ['map_fused']})
        token = first['observations'][0]['observation_token']
        request = backend.request

        def new_frame(payload, timeout_ms):
            reply = request(payload, timeout_ms)
            if isinstance(payload, dict) and payload.get('op') == 'observe_lidar':
                reply['snapshot_id'] = 'snap-2'
            return reply

        runtime.request = new_frame
        await runtime.call('robot_observe', {'sources': ['map_fused']})
        result, _ = await runtime.call('robot_goal', {'request_id': 'selected_frame',
            'reason': 'use original evidence', 'x': 2, 'y': 1, 'observation_token': token})
        self.assertTrue(result['accepted'], result)
        self.assertEqual(backend.motions()[-1]['archive_context']['source_snapshot_id'], 'snap-1')

    async def test_owner_rotation_does_not_implicitly_archive_another_owners_picture(self):
        backend = Backend()
        runtime = RobotRuntime(request=backend.request)
        await runtime.call('robot_observe', {'sources': ['map_fused']})
        await runtime.call('robot_goal', {'request_id': 'before', 'reason': 'first', 'x': 1, 'y': 1})
        await runtime.call('robot_stop', {'reason': 'stop'})
        await runtime.call('robot_goal', {'request_id': 'after', 'reason': 'continue', 'x': 2, 'y': 1})
        self.assertNotIn('source_snapshot_id', backend.motions()[-1]['archive_context'])

    async def test_task_survives_stop_owner_rotation_and_saved_state_restoration(self):
        backend = Backend()
        runtime = RobotRuntime(request=backend.request, task_id='library_trip')
        old_owner = runtime.owner
        await runtime.call('robot_goal', {'request_id': 'before', 'reason': 'first', 'x': 1, 'y': 2})
        stopped, _ = await runtime.call('robot_stop', {'reason': 'pause task'})
        self.assertTrue(stopped['ok'])
        self.assertNotEqual(runtime.owner, old_owner)
        saved = copy.deepcopy(runtime.export())
        with patch.dict(os.environ, {'LONGAN_NAVIGATION_TASK_ID': 'changed_environment'}):
            restored = RobotRuntime(request=backend.request, saved=saved, task_id='changed_argument')
        self.assertEqual(restored.task_id, 'library_trip')
        await restored.call('robot_add_waypoint', {
            'request_id': 'after', 'reason': 'continued', 'waypoint_id': 'gate', 'x': 3, 'y': 4})
        self.assertEqual([p['archive_context']['task_id'] for p in backend.motions()],
                         ['library_trip', 'library_trip'])

    async def test_default_task_uses_environment_or_initial_owner(self):
        with patch.dict(os.environ, {'LONGAN_NAVIGATION_TASK_ID': 'named_mcp_task'}):
            named = RobotRuntime(request=Backend().request)
        self.assertEqual(named.task_id, 'named_mcp_task')
        with patch.dict(os.environ, {'LONGAN_NAVIGATION_TASK_ID': ''}):
            unnamed = RobotRuntime(request=Backend().request)
        self.assertEqual(unnamed.task_id, unnamed.owner)
        self.assertEqual(unnamed.export()['task_id'], unnamed.owner)

    async def test_direct_remove_stop_and_query_do_not_request_archives(self):
        backend = Backend()
        runtime = RobotRuntime('direct', request=backend.request, task_id='direct')
        token = (await runtime.status())['observation_token']
        await runtime.call('robot_move', {'request_id': 'step', 'reason': 'test',
            'observation_token': token, 'lx': 0, 'ly': .3, 'rx': 0, 'duration_s': .2})
        await runtime.call('robot_query', {'request_id': 'step'})
        await runtime.call('robot_stop', {'reason': 'done'})
        self.assertTrue(all('archive_context' not in p for p in backend.calls))
        backend = Backend()
        runtime = RobotRuntime(request=backend.request, task_id='lidar')
        await runtime.call('robot_remove_waypoints', {'request_id': 'remove', 'reason': 'test', 'ids': ['A']})
        self.assertEqual(len(backend.calls), 1)
        self.assertNotIn('archive_context', backend.calls[0])

    async def test_replayed_or_unknown_command_never_adds_capture_rpc_or_redispatches(self):
        backend = Backend()
        backend.lose_receipt = True
        writes = []
        runtime = RobotRuntime(request=backend.request, task_id='lost_reply',
                               checkpoint=lambda value: writes.append(copy.deepcopy(value)))
        args = {'request_id': 'one', 'reason': 'test', 'x': 1, 'y': 2}
        result, _ = await runtime.call('robot_goal', args)
        self.assertTrue(result['command_outcome_unknown'])
        restored = RobotRuntime(request=backend.request, saved=writes[-1])
        replay, _ = await restored.call('robot_goal', args)
        self.assertTrue(replay['replayed'])
        self.assertTrue(replay['command_outcome_unknown'])
        await restored.call('robot_query', {'request_id': 'one'})
        self.assertEqual([p['op'] for p in backend.calls], ['set_lidar_goal', 'query_lidar_goal'])
        self.assertEqual(len(backend.motions()), 1)

    async def test_query_retains_archive_and_prefers_bridge_update(self):
        backend = Backend()
        query_archive = None
        found = True

        def request(payload, timeout_ms):
            result = backend.request(payload, timeout_ms)
            if payload['op'] == 'set_lidar_goal':
                result['radar_archive'] = {'status': 'queued', 'path': '/task/one.png'}
            if payload['op'] == 'query_lidar_goal':
                result.pop('radar_archive', None)
                result['found'] = found
                if query_archive is not None:
                    result['radar_archive'] = copy.deepcopy(query_archive)
            return result

        runtime = RobotRuntime(request=request, task_id='task')
        await runtime.call('robot_goal', {'request_id': 'one', 'reason': 'test', 'x': 1, 'y': 2})
        result, _ = await runtime.call('robot_query', {'request_id': 'one'})
        self.assertEqual(result['radar_archive']['status'], 'queued')
        query_archive = {'status': 'saved', 'path': '/task/one.png'}
        result, _ = await runtime.call('robot_query', {'request_id': 'one'})
        self.assertEqual(result['radar_archive']['status'], 'saved')
        found = False
        query_archive = {'status': 'failed', 'error': 'map_unavailable'}
        result, _ = await runtime.call('robot_query', {'request_id': 'one'})
        self.assertTrue(result['current_status_unknown'])
        self.assertEqual(result['radar_archive'], query_archive)
        self.assertEqual(runtime.export()['records']['one']['receipt']['radar_archive'], query_archive)

    async def test_cli_uses_session_for_task_and_returns_without_capture_wait(self):
        backend = Backend()
        saved_states = []

        def runtime_factory(*args, **kwargs):
            return RobotRuntime(*args, request=backend.request, **kwargs)

        args = SimpleNamespace(backend='lidar', session='library_walk', tool='robot_goal',
                               arguments='{"request_id":"point","reason":"test","x":1,"y":2}')
        with tempfile.TemporaryDirectory() as directory, patch(
                'agent_harness.codex_cli.RobotRuntime', side_effect=runtime_factory):
            result = await run(args, Path(directory), None, saved_states.append)
        self.assertTrue(result['accepted'])
        self.assertEqual(len(backend.calls), 1)
        self.assertEqual(backend.calls[0]['archive_context']['task_id'], 'library_walk')
        self.assertEqual(saved_states[-1]['task_id'], 'library_walk')
        self.assertTrue(saved_states[-1]['dispatched'])


if __name__ == '__main__':
    unittest.main()
