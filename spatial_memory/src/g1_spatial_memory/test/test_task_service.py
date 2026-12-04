"""Independent observation admission must survive stale geometry-directory metadata."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from spatial_task_service import SpatialTasks
from task_marks import TaskMarks


class SessionCacheLifecycleTest(unittest.TestCase):
    def test_switch_purges_all_old_objects_before_an_old_render_can_publish(self):
        with tempfile.TemporaryDirectory() as temp:
            app = SpatialTasks(None, temp)
            def directory(session):
                return dict(session=session, frame='map', allocated_slots=2, delta_head=3)
            app.mirror.update_directory(directory('7'))
            app.mirror.blocks[0] = np.zeros((2, 3))
            app.mirror.counts[0] = 2
            app.mirror.baselines[0] = 3
            app.views.cache['old'] = dict(bytes=4, expires=float('inf'))
            app.views.bytes = 4
            app.surfaces.patches['old'] = {}
            app.surfaces.models['old'] = {}
            app.marks.runtime['old'] = object()
            app.observation_watermarks[('7', 'writer')] = 123
            app.surface_models = 1
            previous = dict(session='7', frame='map')
            app.mirror.update_directory(directory('8'))
            self.assertFalse(app.mirror.blocks or app.mirror.counts or app.mirror.baselines)
            self.assertFalse(app.views.cache or app.views.bytes)
            self.assertFalse(app.surfaces.models or app.surfaces.patches)
            self.assertFalse(app.marks.runtime or app.observation_watermarks)
            self.assertEqual(app.surface_models, 0)
            self.assertEqual(app.views.sample('old', [[0,0]])['status'], 'view_expired')
            # A request can freeze old geometry before invalidation, then reach
            # the renderer only after the switch. It must never allocate a ref.
            row, images = app.views.render({}, previous, [])
            self.assertEqual((row['status'],images), ('map_session_changed', []))
            self.assertFalse(app.views.cache)
            app.views.cache['new'] = dict(bytes=1, expires=float('inf'))
            app.views.bytes = 1
            app.mirror.apply_delta(3,{'X-Spatial-Delta-Status':'history_gap','X-Spatial-Session':'8'},b'')
            app.mirror.update_directory(directory('8'))
            self.assertIn('new',app.views.cache)
            app.close()
            self.assertFalse(app.mirror.directory or app.views.cache or app.views.bytes)


class ServiceObservationTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.service = SpatialTasks(None, self.directory.name)
        self.service.change_session('7')
        self.service.marks = Mock()
        self.service.marks.active_regions.return_value = []
        self.service.surfaces = Mock()
        self.service.surfaces.observe.return_value = dict(status='ok', model_count=19)
        self.scene = dict(session='7', frame='map', fresh=True, directory_age_s=.1, pose_ns='1000000000',
                          sole_available=True, sole_z_m=-.8, height_m=1.8, horizontal_radius_m=4,
                          base=dict(position=[0, 0, 0]))
        self.service.mirror.freeze = lambda: (self.scene, (), 'loading')
        self.headers = {'X-Spatial-' + k: v for k, v in {
            'Session': '7', 'Frame': 'map', 'Observation-Points': '3', 'Sensor-Origin': '0,0,.3',
            'Observation-Stamp-Ns': '1000000000', 'Observation-Source': 'source'}.items()}
        self.payload = np.array([[1, 0, 0], [9, 0, 0], [1, 0, 3]], dtype='<f4').tobytes()

    def tearDown(self):
        self.directory.cleanup()

    def test_directory_fresh_drops_do_not_clear_verified_stream_or_models(self):
        for index, fresh in enumerate([True, False, False, True, False, True]):
            self.scene['fresh'] = fresh
            self.headers['X-Spatial-Observation-Stamp-Ns'] = str(1_000_000_000 + index)
            self.assertTrue(self.service.accept_observation(self.headers, self.payload, reset=index == 0))
        calls = self.service.marks.observe.call_args_list
        self.assertEqual([c.kwargs['reset'] for c in calls], [True, False, False, False, False, False])
        self.assertEqual(self.service.fusion_resets, 1)
        self.assertEqual(self.service.observed, 6)
        self.assertEqual(self.service.surface_models, 19)
        for call in self.service.surfaces.observe.call_args_list:
            np.testing.assert_array_equal(call.args[2], [[1, 0, 0]])

    def test_missing_volume_keeps_scans_and_defers_only_surface_reset(self):
        self.scene['sole_available'] = False
        self.service.last_surface_observed = 123.
        self.assertTrue(self.service.accept_observation(self.headers, self.payload, reset=True))
        self.assertEqual(self.service.last_surface_observed, 0.)
        self.assertEqual(self.service.surface_volume_skips, 1)
        self.service.surfaces.observe.assert_not_called()
        self.assertTrue(self.service.surface_reset_pending)
        self.scene['sole_available'] = True
        self.headers['X-Spatial-Observation-Stamp-Ns'] = '1000000001'
        self.service.accept_observation(self.headers, self.payload)
        self.assertTrue(self.service.surfaces.observe.call_args.kwargs['reset'])
        self.assertFalse(self.service.marks.observe.call_args.kwargs['reset'])
        self.assertFalse(self.service.surface_reset_pending)

    def test_directory_age_and_pose_gap_gate_volume_not_scan_or_reset(self):
        for key, value in [('directory_age_s', 3.), ('pose_ns', '1')]:
            self.headers['X-Spatial-Observation-Stamp-Ns'] = str(int(self.headers['X-Spatial-Observation-Stamp-Ns']) + 1)
            prior = self.scene[key]
            self.scene[key] = value
            self.assertTrue(self.service.accept_observation(self.headers, self.payload))
            self.scene[key] = prior
        self.assertEqual(self.service.marks.observe.call_count, 2)
        self.service.surfaces.observe.assert_not_called()
        self.assertEqual(self.service.fusion_resets, 0)

    def test_session_conflict_defers_without_modifying_estimates(self):
        self.scene['session'] = '8'
        self.assertFalse(self.service.accept_observation(self.headers, self.payload))
        self.service.marks.observe.assert_not_called()
        self.service.surfaces.observe.assert_not_called()
        self.assertEqual(self.service.observation_deferred, 1)
        self.assertEqual(self.service.fusion_resets, 0)

    def test_real_discontinuity_still_resets_both_estimators(self):
        self.service.accept_observation(self.headers, self.payload, reset=True)
        self.headers['X-Spatial-Observation-Stamp-Ns'] = '1000000001'
        self.service.accept_observation(self.headers, self.payload, reset=True)
        self.assertEqual(self.service.fusion_resets, 2)
        self.assertTrue(self.service.marks.observe.call_args.kwargs['reset'])
        self.assertTrue(self.service.surfaces.observe.call_args.kwargs['reset'])

    def test_empty_volume_does_not_refresh_models_or_refine_marks(self):
        self.service.surfaces.observe.return_value = dict(status='empty_observation', model_count=19)
        self.service.marks.active_regions.return_value = [dict(name='test')]
        self.service.last_surface_observed = 123.
        self.service.accept_observation(self.headers, self.payload)
        self.assertEqual(self.service.last_surface_observed, 123.)
        self.service.marks.refine.assert_not_called()

    def test_repeated_and_out_of_order_scans_do_not_refresh_clocks(self):
        self.service.accept_observation(self.headers, self.payload)
        times = self.service.last_observed, self.service.last_surface_observed
        for stamp in ('1000000000', '999999999'):
            self.headers['X-Spatial-Observation-Stamp-Ns'] = stamp
            self.assertFalse(self.service.accept_observation(self.headers, self.payload))
        self.assertEqual(times, (self.service.last_observed, self.service.last_surface_observed))
        self.assertEqual(self.service.observed, 1)
        self.assertEqual(self.service.observation_duplicates, 2)
        self.service.marks.observe.assert_called_once()
        self.assertFalse(self.service.accept_observation(self.headers, self.payload, reset=True))
        self.assertTrue(self.service.surface_reset_pending)
        self.assertEqual(self.service.last_surface_observed, 0.)

    def test_new_write_waits_for_same_session_pose_then_commits_once(self):
        stale = dict(self.scene, fresh=False, status='stale_pose')
        ready = dict(self.scene, fresh=True, status='ok')
        self.service.bridge = Mock()
        self.service.bridge.snapshot.side_effect = [stale, stale, ready]
        self.service.mirror.freeze = lambda **_: (dict(stale), (), 'loading')
        self.service.marks.set.return_value = dict(status='ok')
        with patch('spatial_task_service.time.sleep'):
            self.service.call_scene('set_spatial_marks', dict(marks=[]))
        self.assertEqual(self.service.bridge.snapshot.call_count, 3)
        self.service.marks.set.assert_called_once()
        self.assertTrue(self.service.marks.set.call_args.args[1]['fresh'])

    def test_chest_waits_for_aligned_torso_after_map_pose(self):
        scene = dict(self.scene, fresh=True, status='ok', cloud_complete=True)
        self.service.mirror.freeze = lambda **_: (dict(scene), (), 'ready')
        self.service.bridge = Mock()
        self.service.bridge.snapshot.side_effect = [
            dict(scene, body={'overlay_allowed': False}), dict(scene, body={'overlay_allowed': True})]
        self.service.marks.get.return_value = dict(revision='1', marks=[])
        self.service.views = Mock()
        self.service.views.render.return_value = (dict(status='ok'), [])
        with patch('spatial_task_service.time.sleep'):
            self.service.call_scene('get_spatial_view', dict(view='chest', geometry='raw'))
        self.assertEqual(self.service.bridge.snapshot.call_count, 2)
        self.service.views.render.assert_called_once()

    def test_scan_aligned_link_read_waits_until_requested_link_is_valid(self):
        scene = dict(self.scene, fresh=True, status='ok')
        self.service.mirror.freeze = lambda **_: (dict(scene), (), 'ready')
        self.service.bridge = Mock()
        self.service.bridge.snapshot.return_value = scene
        self.service.marks.get.return_value = dict(marks=[])
        with patch('spatial_task_service.time.sleep'), patch('spatial_task_service.map_transform',
                side_effect=[ValueError('body_unavailable'), np.eye(4)]):
            self.service.call_scene('get_spatial_marks', dict(frame='body/R_hand_base_link', body_time_basis='scan_aligned'))
        self.assertEqual(self.service.bridge.snapshot.call_count, 2)
        self.service.marks.get.assert_called_once()

    def test_scan_aligned_contact_waits_for_finger_in_same_snapshot(self):
        stamp = self.scene['pose_ns']
        body = dict(session='7', frame='map', fresh=True, overlay_allowed=True, status='ok',
                    pose_ns=stamp, joint_ns=stamp, joint_age_ms=7.,
                    links=[dict(name='pelvis', xyz=[.4, 0, 0], quat_xyzw=[0, 0, 0, 1]),
                           dict(name='finger', xyz=[.7, 0, 0], quat_xyzw=[0, 0, 0, 1], hand_side='left')])
        self.service.marks = TaskMarks(Path(self.directory.name) / 'marks.json')
        for frame, link, expected_x in [('body/pelvis', 'finger', .3), ('map', 'body/finger', .7)]:
            with self.subTest(frame=frame):
                scene = dict(self.scene, status='ok')
                self.service.mirror.freeze = lambda **_: (dict(scene), (), 'ready')
                hand = dict(fresh=True, held=False, geometry_available=True, read_span_ms=1., sample_ns=stamp)
                self.service.bridge = Mock()
                self.service.bridge.snapshot.side_effect = [
                    dict(scene, body=dict(body, joint_tick=1, hands={'left': dict(hand, held=True, fresh=False)})),
                    dict(scene, body=dict(body, joint_tick=2, hands={'left': hand}))]
                with patch('spatial_task_service.time.sleep'):
                    reply = self.service.call('get_spatial_marks', dict(
                        frame=frame, body_time_basis='scan_aligned', contact_point=dict(link=link, offset_m=[0, 0, 0])))
                point = json.loads(reply['content'][0]['text'])['contact_point']
                self.assertEqual(point['status'], 'observed')
                self.assertEqual(point['observation']['joint_tick'], 2)
                self.assertAlmostEqual(point['position_m'][0], expected_x)
                self.assertEqual(self.service.bridge.snapshot.call_count, 2)

    def test_epoch_change_during_pose_wait_is_not_rebound(self):
        changed = dict(self.scene, session='8', fresh=True, status='ok')
        self.service.bridge = Mock()
        self.service.bridge.snapshot.return_value = changed
        self.service.mirror.freeze = lambda **_: (dict(self.scene), (), 'ready')
        self.service.marks.set.return_value = dict(status='ok')
        self.service.call_scene('set_spatial_marks', dict(marks=[]))
        scene = self.service.marks.set.call_args.args[1]
        self.assertFalse(scene['fresh'])
        self.assertEqual(scene['status'], 'map_session_changed')
        self.service.bridge.snapshot.assert_called_once()

    def test_complete_geometry_renders_after_pose_recovers_from_loading(self):
        scene = dict(self.scene, fresh=False, status='stale_pose', cloud_complete=True)
        self.service.mirror.freeze = lambda **_: (dict(scene), (), 'loading')
        self.service.bridge = Mock()
        self.service.bridge.snapshot.return_value = dict(scene, fresh=True, status='ok')
        self.service.marks.get.return_value = dict(revision='1', marks=[])
        self.service.views = Mock()
        self.service.views.render.return_value = (dict(status='ok'), [])
        self.service.call_scene('get_spatial_view', dict(geometry='raw'))
        self.service.views.render.assert_called_once()

    def test_refreshed_pose_cannot_inherit_missing_body(self):
        scene=dict(self.scene,status='ok',body=dict(fresh=True,overlay_allowed=True))
        self.service.mirror.freeze=lambda **_: (dict(scene), (), 'ready')
        self.service.bridge=Mock()
        self.service.bridge.snapshot.return_value=dict(self.scene,status='ok')
        self.service.marks.get.return_value=dict(marks=[])
        self.service.call_scene('get_spatial_marks',dict(frame='body/R_hand_base_link'))
        self.assertEqual(self.service.marks.get.call_args.args[1]['body'],{})

    def test_partial_directory_keeps_world_mark_without_reusing_previous_base(self):
        scene = dict(self.scene, status='ok', base=dict(position=[.25, 0, 0], orientation=[0, 0, 0, 1]))
        self.service.mirror.freeze = lambda **_: (dict(scene), (), 'ready')
        self.service.bridge = Mock()
        self.service.bridge.snapshot.return_value = dict(session='7', frame='map')
        self.service.marks = TaskMarks(Path(self.directory.name) / 'marks.json')
        self.service.marks.set(dict(marks=[dict(name='button', mode='fixed', position_m=[.8, 0, .4])]), scene)
        reply = self.service.call('get_spatial_marks', dict(expected_session='7', names=['button'], frame='base',
                                  contact_point=dict(link='R_hand_base_link', offset_m=[0, 0, 0])))
        result = json.loads(reply['content'][0]['text'])
        self.assertFalse(result['frame_observation']['map_fresh'])
        self.assertIsNone(result['frame_observation']['map_pose_ns'])
        mark = result['marks'][0]
        self.assertEqual((mark['map_state'], mark['map_position_m']), ('usable', [.8, 0, .4]))
        self.assertEqual((mark['position_m'], mark['reason']), (None, 'stale_map_pose'))
        self.assertNotIn('from_contact', mark)

    def test_transport_gap_uses_only_same_session_read_only_held_transform(self):
        body=dict(session='7',frame='map',status='ok',fresh=True,held=False,overlay_allowed=True,
                  display_allowed=True,receipt_age_s=.1,joint_age_ms=20.,pose_source_age_ms=5.,
                  pose_ns=self.scene['pose_ns'],joint_ns=self.scene['pose_ns'],links=[dict(name='wrist')])
        self.service.mirror.freeze = lambda **_: (dict(self.scene,status='ok',body=body), (), 'ready')
        self.service.bridge=Mock()
        self.service.bridge.snapshot.side_effect=OSError('bridge unreachable')
        self.service.marks.get.return_value=dict(marks=[])
        self.service.call_scene('get_spatial_marks',dict(frame='body/wrist'))
        scene=self.service.marks.get.call_args.args[1]
        self.assertFalse(scene['fresh'] or scene['body']['fresh'] or scene['body']['overlay_allowed'])
        self.assertTrue(scene['body']['held'])
        self.assertIsNone(scene['base'])
        self.assertEqual(scene['body']['joint_ns'],self.scene['pose_ns'])
        self.assertFalse(body['held'])
        self.service.mirror.freeze=Mock(side_effect=[(dict(self.scene,body=body),(), 'ready'),
                                                      (dict(self.scene,session='8',body=body),(), 'ready')])
        self.service.call_scene('get_spatial_marks',dict(frame='body/wrist'))
        self.assertEqual(self.service.marks.get.call_args.args[1]['body'],{})


if __name__ == '__main__':
    unittest.main()
