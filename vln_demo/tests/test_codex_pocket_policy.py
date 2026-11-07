"""Native camera tools expose Pocket controls without robot motion or stale retries."""
import asyncio
import copy
import unittest
from unittest.mock import AsyncMock, patch

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import SOURCES, TOOLS
from test_codex_runtime import Backend


class PocketPolicyTests(unittest.IsolatedAsyncioTestCase):
    def runtime(self):
        backend = Backend()
        request = backend.request

        def rpc(payload, timeout_ms):
            if isinstance(payload, dict) and payload.get('op') == 'pocket3_control':
                backend.calls.append(copy.deepcopy(payload))
                return {'ok': True, 'success': True, 'accepted': True, 'outcome': 'accepted'}
            return request(payload, timeout_ms)

        return RobotRuntime(request=rpc), backend

    def test_catalogue_exposes_pocket_and_metric_goals(self):
        self.assertTrue({'pocket3', 'pocket3_hd', 'camera_state'} <= set(SOURCES))
        self.assertFalse({'map_fused', 'map_grid', 'gps'} & set(SOURCES))
        self.assertNotIn('robot_goal_pixel', TOOLS)
        self.assertIn('set_pocket3_control', TOOLS)
        for name in ('robot_set_final', 'robot_append_final', 'robot_add_waypoint'):
            schema = TOOLS[name]['inputSchema']
            self.assertTrue({'x', 'y'} <= set(schema['required']))
            self.assertFalse({'u', 'v'} & set(schema['properties']))

    async def test_each_control_dispatches_once_and_conflicting_reuse_is_rejected(self):
        runtime, backend = self.runtime()
        for control, value in [('pan_deg', 30), ('tilt_deg', -10), ('zoom_ratio', 2.5), ('zoom_raw', 250)]:
            args = {'request_id': control, 'control': control, 'value': value}
            result, images = await runtime.call('set_pocket3_control', args)
            replay, _ = await runtime.call('set_pocket3_control', args)
            conflict, _ = await runtime.call('set_pocket3_control', {**args, 'value': value + 1})
            self.assertTrue(result['ok'], result)
            self.assertEqual(images, [])
            self.assertTrue(replay['replayed'])
            self.assertEqual(conflict['error'], 'request_id_conflict')
        self.assertEqual(len(backend.calls), 4)
        self.assertTrue(all(call['op'] == 'pocket3_control' for call in backend.calls))
        await runtime.close()
        self.assertEqual(len(backend.calls), 4, 'Camera-only calls must not create motion to cancel')

    async def test_invalid_controls_never_reach_bridge(self):
        runtime, backend = self.runtime()
        for control, value in [('roll_deg', 10), ('pan_deg', True), ('tilt_deg', float('inf')),
                               ('zoom_ratio', float('nan')), ('zoom_raw', 2.5)]:
            result, _ = await runtime.call('set_pocket3_control', {
                'request_id': 'invalid', 'control': control, 'value': value})
            self.assertFalse(result['ok'], result)
        self.assertEqual(backend.calls, [])
        self.assertEqual(runtime.records, {})

    async def test_unknown_control_is_persisted_and_replay_does_not_send_again(self):
        runtime, backend = self.runtime()
        runtime.rpc = AsyncMock(return_value={'ok': False, 'transport_unknown': True,
                                               'error': 'bridge_unavailable'})
        args = {'request_id': 'uncertain', 'control': 'pan_deg', 'value': 20}
        first, _ = await runtime.call('set_pocket3_control', args)
        restored = RobotRuntime(request=backend.request, saved=runtime.export())
        replay, _ = await restored.call('set_pocket3_control', args)
        self.assertFalse(first['ok'])
        self.assertTrue(replay['replayed'])
        self.assertTrue(replay['transport_unknown'])
        runtime.rpc.assert_awaited_once()
        self.assertEqual(backend.calls, [])

    async def test_aim_returns_both_native_images_and_archives_without_rereading(self):
        runtime, backend = self.runtime()
        frames = {stream: {'jpeg_base64': backend.image} for stream in ('low', 'hd')}
        observer = AsyncMock(return_value=({'ok': True, 'resolution': 'both'}, frames))
        args = {'request_id': 'look', 'pan_deg': 0, 'tilt_deg': 0, 'resolution': 'both'}
        with patch('agent_harness.pocket3_observation.Pocket3Observer.observe', observer):
            result, images = await runtime.call('robot_camera', args)
            replay, duplicate_images = await runtime.call('robot_camera', args)
        self.assertTrue(result['ok'], result)
        self.assertTrue(replay['replayed'])
        self.assertEqual(duplicate_images, [])
        self.assertEqual([frame['source'] for frame in images], ['pocket3', 'pocket3_hd'])
        self.assertEqual(len(backend.calls), 1)
        self.assertEqual(backend.calls[0]['op'], 'archive_information')
        self.assertEqual(backend.calls[0]['tool'], 'robot_camera')
        self.assertEqual(backend.calls[0]['images'][0]['data'], backend.image)
        observer.assert_awaited_once()

    async def test_state_read_and_control_wait_for_in_progress_aim(self):
        runtime, backend = self.runtime()
        entered, release = asyncio.Event(), asyncio.Event()

        async def aim(*args, **kwargs):
            entered.set()
            await release.wait()
            return {'ok': True}, {}

        with patch('agent_harness.pocket3_observation.Pocket3Observer.observe', side_effect=aim):
            aim_task = asyncio.create_task(runtime.call('robot_camera', {
                'request_id': 'aim', 'pan_deg': 0, 'tilt_deg': 0, 'resolution': 'low'}))
            await entered.wait()
            state_task = asyncio.create_task(runtime.observation('camera_state'))
            control_task = asyncio.create_task(runtime.call('set_pocket3_control', {
                'request_id': 'zoom', 'control': 'zoom_ratio', 'value': 2}))
            await asyncio.sleep(0)
            self.assertEqual(backend.calls, [])
            release.set()
            await asyncio.gather(aim_task, state_task, control_task)
        self.assertEqual(backend.calls[0], 'pocket3_state')
        self.assertEqual(backend.calls[1]['op'], 'pocket3_control')


if __name__ == '__main__':
    unittest.main()
