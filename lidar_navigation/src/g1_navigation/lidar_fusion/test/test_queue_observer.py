"""Read-only native queue observation tests; no ROS or motor output."""
import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lidar_fusion.queue_observer import QueueObservationState, encoded


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now

    @property
    def ns(self):
        return int(self.now * 1e9)


class QueueObserverTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.observer = QueueObservationState(self.clock)
        self.adapter = dict(protocol='jiarun_queue', map_session_id='queue-session',
                            generation=7, control_epoch=7, status='tracking', reason='native_tracking',
                            owner_id='owner', manual_latched=False, remote_active=False,
                            operator_paused=False, sdk_paused=False,
                            active_goal=dict(goal_id='goal', x=3., y=4., progress=1., status='tracking'),
                            pending_goal=None, last_goal=None,
                            waypoint_queue=dict(revision=4, intermediates=[], final_goal={'id': 'last'},
                                                has_final=True, active_id='last', completed=False))
        self.assertTrue(self.observer.update_adapter(self.adapter))

    def refresh_sensors(self):
        self.assertTrue(self.observer.update_pose(0, 0, .2, self.clock.ns))
        self.assertTrue(self.observer.update_grid(2, 2, .1, 0, 0, [0, 100, -1, 0], self.clock.ns))
        self.assertTrue(self.observer.update_lio(True, self.clock.ns, self.clock.ns))
        self.assertTrue(self.observer.update_bridge(dict(ready=True, manual_latched=False, remote_active=False)))

    def renderer(self, session='queue-session'):
        return dict(session_id=session, sequence=9, rendered_stamp_ns=self.clock.ns-100000000,
                    render_ms=4.2, images=dict(overview='b3ZlcnZpZXc=', local='bG9jYWw='),
                    overview=dict(xmin=-1, xmax=9, ymin=-1, ymax=9, pixels_per_metre=10,
                                  plot_rect=[0, 0, 100, 100], width=100, height=100,
                                  source_grid_topic='/esdf_map',
                                  display_semantics='planning_clearance_not_observed_free'),
                    local=dict(xmin=-2, xmax=2, ymin=-2, ymax=2, pixels_per_metre=25,
                               plot_rect=[0, 0, 100, 100], width=100, height=100))

    def test_native_queue_owns_execution_and_sensor_fields_stay_measured(self):
        self.refresh_sensors()
        self.observer.update_path([(0., 0.), (3., 4.)])
        incoming = dict(self.adapter, pose={'x': 999}, observation_stamp_ns=1,
                        health={'map': False}, observation_ages={'grid_received_s': 999})
        self.observer.update_adapter(incoming)
        state = self.observer.state(self.clock.ns)
        self.assertEqual(state['pose'], dict(x=0, y=0, yaw=.2))
        self.assertEqual(state['observation_stamp_ns'], self.clock.ns)
        self.assertEqual(state['waypoint_queue'], self.adapter['waypoint_queue'])
        self.assertEqual(state['reason'], 'native_tracking')
        self.assertEqual(state['distances']['goal_straight_line_m'], 5.)
        self.assertEqual(state['distances']['active_path_remaining_m'], 4.)
        self.assertEqual(state['observation_ages']['grid_received_s'], 0.)
        self.assertTrue(all(state['health'].values()))
        self.assertEqual(self.observer.core.records, {})

    def test_current_native_flags_do_not_inherit_legacy_takeover_reason(self):
        self.observer.core.reason = 'manual_takeover'
        self.observer.update_bridge(dict(ready=False, manual_latched=True, reason='manual_takeover'))
        self.observer.update_adapter(dict(self.adapter, active_goal=None, status='idle', reason='waiting_for_goal'))
        state = self.observer.state(self.clock.ns)
        self.assertEqual(state['status'], 'idle')
        self.assertEqual(state['reason'], 'waiting_for_goal')
        self.assertFalse(state['manual_latched'])
        self.assertTrue(state['ready'])
        self.assertEqual(state['distances']['active_path_total_m'], 0.)

    def test_explicit_pause_is_reported_without_mutating_native_work(self):
        value = dict(self.adapter, status='paused', reason='operator_pause', operator_paused=True)
        self.observer.update_adapter(value)
        state = self.observer.state(self.clock.ns)
        self.assertFalse(state['ready'])
        self.assertEqual(state['active_goal'], value['active_goal'])
        self.assertEqual(self.observer.adapter, value)

    def test_sensor_ages_do_not_refresh_when_adapter_or_snapshots_repeat(self):
        self.refresh_sensors()
        self.clock.now += 5
        self.observer.update_adapter(self.adapter)
        snapshot = self.observer.snapshot(self.clock.ns)
        self.assertEqual(snapshot['observation_stamp_ns'], self.clock.ns-5000000000)
        self.assertEqual(snapshot['observation_ages']['grid_received_s'], 5.)
        self.assertEqual(snapshot['observation_ages']['lio_source_s'], 5.)
        self.assertFalse(snapshot['health']['map'])
        self.assertEqual(snapshot['status'], 'tracking')
        self.assertEqual(snapshot['reason'], 'native_tracking')

    def test_snapshot_preserves_paired_image_geometry_and_actual_draw_time(self):
        renderer = self.renderer()
        self.observer.update_renderer(renderer)
        self.clock.now += 1
        snapshot = self.observer.snapshot(self.clock.ns)
        self.assertEqual(snapshot['images'], renderer['images'])
        self.assertEqual(snapshot['views']['overview'], renderer['overview'])
        self.assertEqual(snapshot['rendered_stamp_ns'], renderer['rendered_stamp_ns'])
        self.assertEqual(snapshot['snapshot_published_stamp_ns'], self.clock.ns)
        self.assertEqual(snapshot['renderer']['sequence'], 9)
        self.assertEqual(snapshot['observation_ages']['renderer_received_s'], 1.)
        self.assertNotIn('render_errors', snapshot)
        snapshot['views']['overview']['xmin'] = 99
        self.assertEqual(self.observer.snapshot(self.clock.ns)['views']['overview']['xmin'], -1)

    def test_foreign_renderer_frame_is_not_returned(self):
        self.observer.update_renderer(self.renderer('old-map'))
        snapshot = self.observer.snapshot(self.clock.ns)
        self.assertEqual(snapshot['images'], {})
        self.assertEqual(snapshot['views'], {})
        self.assertEqual(snapshot['render_errors']['overview'], 'renderer_session_mismatch')
        self.assertEqual(snapshot['rendered_stamp_ns'], 0)

    def test_new_native_session_clears_observation_and_renderer_pairing(self):
        self.refresh_sensors()
        self.observer.update_renderer(self.renderer())
        self.observer.update_controller(dict(mode='tracking', progress_m=2.))
        self.observer.update_adapter(dict(self.adapter, map_session_id='new-map'))
        snapshot = self.observer.snapshot(self.clock.ns)
        self.assertEqual(snapshot['map_session_id'], 'new-map')
        self.assertIsNone(snapshot['pose'])
        self.assertEqual(snapshot['observation_stamp_ns'], 0)
        self.assertEqual(snapshot['images'], {})
        self.assertNotIn('controller', snapshot)
        self.assertEqual(snapshot['history']['active_columns'], 0)

    def test_grid_resolution_cannot_create_an_unrelated_session(self):
        self.refresh_sensors()
        self.clock.now += .1
        self.assertTrue(self.observer.update_grid(1, 1, .2, 0, 0, [0], self.clock.ns))
        self.assertEqual(self.observer.core.session_id, 'queue-session')
        self.assertEqual(self.observer.core.pose['x'], 0)
        self.assertFalse(self.observer.update_grid(1, 1, 0., 0, 0, [0], self.clock.ns+1))
        self.assertEqual(self.observer.core.resolution, .2)

    def test_replayed_pose_lio_and_grid_cannot_refresh_observations(self):
        self.refresh_sensors()
        stamp = self.clock.ns
        self.clock.now += 1
        self.assertFalse(self.observer.update_pose(5, 0, 0, stamp-1))
        self.assertFalse(self.observer.update_lio(True, stamp, self.clock.ns))
        self.assertFalse(self.observer.update_grid(2, 2, .1, 0, 0, [0]*4, stamp))
        self.assertEqual(self.observer.state(self.clock.ns)['observation_ages']['odometry_received_s'], 1.)
        self.assertEqual(self.observer.state(self.clock.ns)['map_session_id'], 'queue-session')

    def test_latest_history_snapshot_replaces_count_and_keeps_source_time(self):
        self.observer.core.update_history(30, self.clock.ns)
        self.clock.now += 1
        self.observer.core.update_history(4, self.clock.ns-1000000000)
        state = self.observer.state(self.clock.ns)
        self.assertEqual(state['history']['active_columns'], 4)
        self.assertEqual(state['observation_ages']['history_source_s'], 1.)
        self.assertEqual(state['observation_ages']['history_received_s'], 0.)
        self.assertFalse(hasattr(self.observer.core, 'history_points'))

    def test_malformed_json_does_not_replace_valid_observation(self):
        original = copy.deepcopy(self.observer.adapter)
        self.assertFalse(self.observer.update_adapter(dict(self.adapter, generation=float('nan'))))
        self.assertFalse(self.observer.update_adapter(dict(self.adapter, map_session_id=None)))
        self.assertFalse(self.observer.update_controller(dict(progress_m=float('inf'))))
        self.assertEqual(self.observer.adapter, original)
        encoded(self.observer.snapshot(self.clock.ns))

    def test_controller_reason_does_not_override_queue_result(self):
        self.observer.update_controller(dict(mode='stopped', reason='goal_reached', progress_m=8.))
        state = self.observer.state(self.clock.ns)
        self.assertEqual(state['status'], 'tracking')
        self.assertEqual(state['reason'], 'native_tracking')
        self.assertEqual(state['controller']['reason'], 'goal_reached')


if __name__ == '__main__':
    unittest.main()
