"""Offline state acceptance tests; no ROS, network or motor output. Map drawing is covered by the
C++ fusion_map_renderer tests."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lidar_fusion.core import FusionState


class Clock:
    def __init__(self):
        self.now = 100.0
    def __call__(self):
        return self.now
    @property
    def ns(self):
        return int(self.now * 1e9)
    def advance(self, seconds):
        self.now += seconds


class FusionAcceptance(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.state = FusionState(self.clock)
        self.refresh()

    def test_finite_overflow_coordinates_do_not_break_state(self):
        result = self.state.submit(self.request(x=1.7e308, y=1.7e308), self.clock.ns)
        self.assertFalse(result['accepted'])
        self.assertFalse(self.state.update_pose(1.7e308, 0, 0, self.clock.ns+1))
        self.assertEqual(self.state.state(self.clock.ns)['pose'], dict(x=0, y=0, yaw=0))

    def test_nonfinite_execution_event_cannot_poison_status_json(self):
        record = self.submit()
        self.assertFalse(self.state.event(self.event(record, 'tracking', progress=math.nan)))
        self.assertFalse(self.state.event(self.event(record, 'tracking', has_endpoint=True,
                                                     endpoint_x=math.inf, endpoint_y=0)))
        self.assertEqual(self.state.records['a']['status'], 'accepted')

    def refresh(self):
        self.state.update_bridge(dict(boot_id='sdk-one', control_epoch=71, ready=True,
                                      manual_latched=False, remote_active=False, remote_fresh=True))
        self.state.update_pose(0, 0, 0, self.clock.ns)
        self.state.update_grid(2, 2, .1, 0, 0, [100, 0, -1, 100], self.clock.ns)
        self.state.update_lio(True)

    def request(self, goal_id='a', **extra):
        value = dict(goal_id=goal_id, owner_id='task-owner', map_session_id=self.state.session_id,
                     control_epoch=self.state.epoch, x=2.0, y=1.0, has_yaw=False, yaw=0.0, reason='target')
        value.update(extra)
        return value

    def submit(self, goal_id='a', **extra):
        result = self.state.submit(self.request(goal_id, **extra), self.clock.ns)
        self.assertTrue(result.get('accepted'), result)
        return result

    def event(self, record, state, **extra):
        value = {key: record[key] for key in ('goal_id', 'map_session_id', 'generation', 'control_epoch')}
        value.update(state=state, reason='test', progress=.4)
        value.update(extra)
        return value

    def test_resolution_change_restarts_even_an_entirely_unknown_grid(self):
        state = FusionState(self.clock)
        self.assertTrue(state.update_grid(2, 2, .1, -10, -10, [-1]*4, self.clock.ns))
        session = state.session_id
        self.clock.advance(.1)
        self.assertTrue(state.update_grid(1, 2, .2, 1, 2, [-1, 100], self.clock.ns))
        self.assertNotEqual(state.session_id, session)
        self.assertEqual(state.reason, 'grid_resolution_changed')
        self.assertEqual(state.resolution, .2)

    def test_duplicate_or_older_observation_does_not_refresh_health(self):
        stamp = self.state.observation_stamp_ns
        received = self.state.grid_received
        self.clock.advance(.2)
        self.assertFalse(self.state.update_grid(1, 1, .1, 0, 0, [0], stamp))
        self.assertFalse(self.state.update_grid(1, 1, .1, 0, 0, [0], stamp-1))
        self.assertEqual(self.state.grid_received, received)

    def test_bad_grid_shape_and_resolution_are_rejected(self):
        self.assertFalse(self.state.update_grid(2, 2, .1, 0, 0, [100], self.clock.ns+1))
        self.assertFalse(self.state.update_grid(1, 1, 0, 0, 0, [100], self.clock.ns+1))
        self.assertFalse(self.state.update_grid(1, 1, math.nan, 0, 0, [100], self.clock.ns+1))

    def test_manual_motion_keeps_mapping_and_full_path(self):
        self.submit()
        self.state.update_bridge(dict(boot_id='sdk-one', control_epoch=72, ready=False,
                                      manual_latched=True, remote_active=True))
        self.assertEqual(self.state.records['a']['status'], 'cancelled')
        self.assertFalse(self.state.ready(self.clock.ns))
        start = dict(self.state.start)
        for x, y in [(1., 0.), (1., 1.), (2., 1.)]:
            self.clock.advance(.1)
            self.assertTrue(self.state.update_pose(x, y, .3, self.clock.ns))
            self.state.update_grid(1, 1, .1, x, y, [100], self.clock.ns)
        self.assertEqual(self.state.start, start)
        self.assertEqual(self.state.path_samples, 4)
        self.assertAlmostEqual(self.state.path_length, 3)
        self.assertEqual(self.state.pose['x'], 2)

    def test_missing_handheld_messages_do_not_block_a_healthy_navigation_bridge(self):
        self.state.update_bridge(dict(boot_id='sdk-one', control_epoch=71, ready=True,
                                      manual_latched=False, remote_active=False, remote_fresh=False,
                                      sdk_status_fresh=True, reason='ready'))
        self.assertTrue(self.state.ready(self.clock.ns))
        self.submit()
        status = self.state.state(self.clock.ns)
        self.assertFalse(status['remote_fresh'])
        self.assertTrue(status['sdk_status_fresh'])
        self.assertEqual(status['bridge_reason'], 'ready')
        # SDK/ROS heartbeat loss is diagnostic only.
        self.clock.advance(.26)
        self.assertTrue(self.state.ready())

    def test_automatic_handheld_release_requires_a_new_goal_at_the_latest_position(self):
        original = self.submit()
        self.state.event(self.event(original, 'tracking'))
        self.state.update_bridge(dict(boot_id='sdk-one', control_epoch=72, ready=False,
                                      manual_latched=True, remote_active=True, remote_fresh=True,
                                      reason='manual_takeover'))
        self.assertEqual(self.state.records['a']['status'], 'cancelled')
        self.clock.advance(.1)
        self.state.update_pose(1., 2., .3, self.clock.ns)
        self.state.update_bridge(dict(boot_id='sdk-one', control_epoch=73, ready=True,
                                      manual_latched=False, remote_active=False, remote_fresh=False,
                                      reason='ready'))
        status = self.state.state(self.clock.ns)
        self.assertTrue(status['ready'])
        self.assertEqual(status['status'], 'idle')
        self.assertEqual(status['reason'], 'manual_takeover')
        self.assertEqual(status['pose'], dict(x=1., y=2., yaw=.3))
        self.assertIsNone(status['active_goal'])
        self.assertIsNone(status['pending_goal'])
        self.assertIsNone(self.state.owner_id)
        self.assertFalse(self.state.event(self.event(original, 'tracking')))
        self.assertTrue(self.state.submit(self.request('late', control_epoch=71), self.clock.ns)['accepted'])
        fresh = self.submit('new', x=3., y=2.)
        self.assertEqual(fresh['control_epoch'], 73)
        self.assertGreater(fresh['generation'], original['generation'])

    def test_handheld_reason_and_active_flag_are_not_lost_in_manager_status(self):
        self.submit()
        state = dict(boot_id='sdk-one', control_epoch=72, ready=False,
                     manual_latched=False, remote_active=True, remote_fresh=True,
                     sdk_status_fresh=True, reason='invalid_handheld')
        self.state.update_bridge(state)
        self.assertFalse(self.state.ready(self.clock.ns))
        self.assertEqual(self.state.records['a']['reason'], 'invalid_handheld')
        generation = self.state.generation
        self.state.update_bridge(state)
        self.assertEqual(self.state.generation, generation)
        status = self.state.state(self.clock.ns)
        self.assertEqual(status['status'], 'manual')
        self.assertEqual(status['reason'], 'invalid_handheld')
        self.assertEqual(status['bridge_reason'], 'invalid_handheld')
        self.assertEqual(self.state.submit(self.request('blocked'), self.clock.ns)['error'],
                         'invalid_handheld')

    def test_epoch_change_without_actual_manual_state_is_not_a_takeover(self):
        original = self.submit()
        self.state.update_bridge(dict(boot_id='sdk-one', control_epoch=73, ready=True,
                                      manual_latched=False, remote_active=False, reason='ready'))
        self.assertTrue(self.state.ready(self.clock.ns))
        self.assertTrue(self.state.event(self.event(original, 'tracking')))
        self.assertEqual(self.state.active_id, 'a')

    def test_explicit_reset_starts_new_coordinate_session(self):
        record = self.submit()
        old_session = self.state.session_id
        self.state.reset('localization_restarted')
        self.assertNotEqual(self.state.session_id, old_session)
        self.assertEqual(self.state.path_samples, 0)
        self.assertIsNone(self.state.resolution)
        self.assertIsNone(self.state.start)
        self.assertEqual(self.state.records['a']['status'], 'cancelled')
        self.assertFalse(self.state.event(self.event(record, 'tracking')))

    def test_odometry_clock_rollback_resets_map(self):
        old_session = self.state.session_id
        self.assertTrue(self.state.update_pose(9, 8, .1, self.clock.ns-10))
        self.assertNotEqual(self.state.session_id, old_session)
        self.assertEqual(self.state.path_length, 0)
        self.assertEqual(self.state.path_samples, 1)
        self.assertEqual(self.state.start['x'], 9)

    def test_duplicate_pose_does_not_refresh_or_add_length(self):
        received = self.state.pose_received
        self.clock.advance(.2)
        self.assertFalse(self.state.update_pose(20, 20, 0, self.state.pose_stamp_ns))
        self.assertEqual(self.state.pose_received, received)
        self.assertEqual(self.state.path_samples, 1)
        self.assertEqual(self.state.path_length, 0)

    def test_resolution_change_resets_coordinate_session(self):
        old_session = self.state.session_id
        self.clock.advance(.1)
        self.state.update_grid(1, 1, .2, 4, 6, [100], self.clock.ns)
        self.assertNotEqual(self.state.session_id, old_session)
        self.assertEqual(self.state.resolution, .2)

    def test_idempotent_submit_preserves_generation(self):
        a = self.submit()
        duplicate = self.state.submit(self.request(), self.clock.ns)
        self.assertTrue(duplicate['accepted'])
        self.assertEqual(duplicate['generation'], a['generation'])
        conflict = self.state.submit(self.request(x=9), self.clock.ns)
        self.assertEqual(conflict['error'], 'goal_id_conflict')
        self.assertEqual(self.state.records['a']['x'], 2)

    def test_goal_identity_coordinates_and_optional_metadata(self):
        for changes, error in [({'goal_id': ''}, 'missing_goal_identity'),
                               ({'x': math.nan}, 'invalid_goal_coordinates'),
                               ({'x': True}, 'invalid_goal_coordinates')]:
            self.assertEqual(self.state.submit(self.request(**changes), self.clock.ns)['error'], error)
        result = self.submit('metadata', owner_id='', map_session_id='past', control_epoch=0)
        self.assertEqual(result['owner_id'], '')
        self.assertEqual(result['map_session_id'], 'past')

    def test_optional_yaw_is_distinct_from_world_zero_heading(self):
        a = self.submit('a', has_yaw=False, yaw=0)
        self.assertFalse(a['has_yaw'])
        b = self.submit('b', has_yaw=True, yaw=1.2)
        self.assertTrue(b['has_yaw'])
        self.assertEqual(b['yaw'], 1.2)

    def test_latest_target_replaces_and_late_events_are_ignored(self):
        a = self.submit('a')
        self.assertTrue(self.state.event(self.event(a, 'tracking')))
        b = self.submit('b', x=3.)
        c = self.submit('c', x=4.)
        self.assertEqual(self.state.records['a']['status'], 'superseded')
        self.assertEqual(self.state.records['b']['status'], 'superseded')
        self.assertFalse(self.state.event(self.event(a, 'tracking')))
        self.assertFalse(self.state.event(self.event(b, 'failed')))
        self.assertEqual(self.state.pending_id, 'c')
        self.assertTrue(self.state.event(self.event(c, 'tracking', has_endpoint=True, endpoint_x=4.1, endpoint_y=1)))
        self.assertEqual(self.state.active_id, 'c')
        self.assertIsNone(self.state.pending_id)
        self.assertEqual(self.state.records['c']['actual_endpoint']['x'], 4.1)

    def test_event_metadata_is_reporting_and_cancelled_receipt_stays_terminal(self):
        a = self.submit()
        event = self.event(a, 'tracking', generation=0, control_epoch=0, map_session_id='old')
        self.assertTrue(self.state.event(event))
        self.assertEqual(self.state.active_id, 'a')
        self.state.cancel('task-owner', 'a', 'explicit stop')
        self.assertFalse(self.state.event(event))

    def test_tracking_does_not_regress_on_delayed_planned_event(self):
        a = self.submit()
        self.state.event(self.event(a, 'tracking'))
        self.state.event(self.event(a, 'planned'))
        self.assertEqual(self.state.records['a']['status'], 'tracking')

    def test_actual_manual_takeover_invalidates_pending_and_executing(self):
        a = self.submit()
        self.state.event(self.event(a, 'tracking'))
        self.state.update_bridge(dict(boot_id='sdk-one', control_epoch=72, ready=False,
                                      manual_latched=True, remote_active=True))
        self.assertIsNone(self.state.active_id)
        self.assertIsNone(self.state.pending_id)
        self.assertFalse(self.state.event(self.event(a, 'tracking')))
        self.assertEqual(self.state.submit(self.request('b', control_epoch=71), self.clock.ns)['error'],
                         'manual_takeover')

    def test_sdk_boot_and_epoch_metadata_changes_do_not_invalidate(self):
        a = self.submit()
        self.state.update_bridge(dict(boot_id='sdk-two', control_epoch=0, ready=False, manual_latched=False))
        self.assertTrue(self.state.event(self.event(a, 'tracking')))
        self.assertEqual(self.state.records['a']['status'], 'tracking')
        self.assertTrue(self.state.ready())

    def test_cancel_is_owner_scoped_and_late_events_do_not_revive(self):
        a = self.submit()
        self.assertFalse(self.state.cancel('another-owner', 'a', 'not mine'))
        self.assertEqual(self.state.records['a']['status'], 'accepted')
        self.assertTrue(self.state.cancel('task-owner', 'a', 'Ctrl+C'))
        self.assertEqual(self.state.records['a']['reason'], 'Ctrl+C')
        self.assertFalse(self.state.event(self.event(a, 'tracking')))
        self.assertFalse(self.state.submit(self.request(), self.clock.ns)['accepted'])

    def test_health_reports_missing_and_stale_streams_without_motion_permit(self):
        self.assertTrue(self.state.ready(self.clock.ns))
        self.assertFalse(self.state.health(self.clock.ns+600000000)['odometry'])
        self.assertFalse(self.state.health(self.clock.ns-60000000)['odometry'])
        self.assertFalse(self.state.health(self.clock.ns+2100000000)['map'])
        self.state.update_lio(False)
        self.clock.advance(3)
        self.assertFalse(self.state.health()['bridge'])
        self.assertTrue(self.state.ready())
        self.assertTrue(self.state.execution_authorized())
        self.submit('without-health')
        empty = FusionState(self.clock)
        self.assertTrue(empty.submit(dict(goal_id='no-streams', x=1., y=2., has_yaw=False, yaw=0.), self.clock.ns)['accepted'])

    def test_cancel_before_acceptance_tombstones_unknown_goal(self):
        self.state.cancel('task-owner', 'not-yet-received', 'cancel unknown result')
        result = self.state.submit(self.request('not-yet-received'), self.clock.ns)
        self.assertFalse(result['accepted'])
        self.assertEqual(result['error'], 'cancelled_before_acceptance')

    def test_owner_scope_cancel_does_not_close_future_requests(self):
        self.state.cancel('task-owner', '', 'task ended')
        self.assertTrue(self.state.submit(self.request('future'), self.clock.ns)['accepted'])

    def test_distance_and_reached_are_not_acceptance(self):
        a = self.submit(x=3, y=4)
        state = self.state.state(self.clock.ns)
        self.assertEqual(state['distances']['goal_straight_line_m'], 5)
        self.assertEqual(state['status'], 'accepted')
        self.state.event(self.event(a, 'reached', progress=1))
        self.assertEqual(self.state.records['a']['status'], 'reached')
        self.assertIsNone(self.state.active_id)
        self.assertIsNone(self.state.pending_id)
        self.assertFalse(self.state.event(self.event(a, 'tracking')))

    def test_live_retry_keeps_receipt_without_regressing_execution(self):
        a = self.submit()
        self.state.event(self.event(a, 'planned'))
        for reason in ('planning_retry', 'waiting_for_invalid_lio_tracking'):
            self.clock.advance(2)
            self.state.event(self.event(a, 'planning', reason=reason))
            self.assertFalse(self.state.expire_pending())
            self.assertEqual(self.state.records['a']['status'], 'planned')
        self.state.event(self.event(a, 'tracking', progress=1.5))
        self.state.event(self.event(a, 'planning', reason='planning_retry'))
        self.assertEqual(self.state.records['a']['status'], 'tracking')
        self.assertEqual(self.state.records['a']['progress'], 1.5)
        self.state.cancel('task-owner', 'a', 'operator stop')
        self.assertFalse(self.state.event(self.event(a, 'planning', reason='planning_retry')))
        self.assertEqual(self.state.records['a']['status'], 'cancelled')

    def test_failed_planning_is_terminal(self):
        a = self.submit()
        self.state.planned_path = [(0, 0), (2, 1)]
        self.assertTrue(self.state.event(self.event(a, 'failed')))
        self.assertIsNone(self.state.pending_id)
        self.assertEqual(self.state.planned_path, [])
        self.assertFalse(self.state.event(self.event(a, 'tracking')))

    def test_other_owner_can_replace_and_old_scope_cannot_cancel_new_goal(self):
        self.submit()
        b = self.submit('b', owner_id='new-task')
        self.assertEqual(self.state.records['a']['status'], 'superseded')
        self.assertFalse(self.state.cancel('task-owner', '', 'old task stop'))
        self.assertEqual(self.state.pending_id, 'b')
        self.assertEqual(self.state.owner_id, 'new-task')
        self.assertTrue(self.state.event(self.event(b, 'reached')))
        self.assertIsNone(self.state.owner_id)

    def test_failed_handed_off_goal_does_not_need_client_cleanup(self):
        a = self.submit()
        self.state.event(self.event(a, 'failed', reason='invalid_lio'))
        self.assertIsNone(self.state.owner_id)
        self.assertTrue(self.state.submit(self.request('b', owner_id='new-task'), self.clock.ns)['accepted'])

    def test_observer_staleness_does_not_revoke_execution_ownership(self):
        a = self.submit()
        self.state.event(self.event(a, 'tracking'))
        generation = self.state.generation
        self.clock.advance(3)
        self.assertTrue(self.state.ready(self.clock.ns))
        self.assertTrue(self.state.execution_authorized())
        self.assertEqual(self.state.generation, generation)
        status = self.state.state(self.clock.ns)
        self.assertEqual(status['execution_owner'], 'radar')
        self.assertEqual(status['observation_ages']['grid_received_s'], 3)
        self.submit('b')
        self.state.update_bridge(dict(boot_id='sdk-one', control_epoch=72, ready=False,
                                      manual_latched=True, remote_active=True))
        self.assertFalse(self.state.execution_authorized())
        self.assertEqual(self.state.records['b']['status'], 'cancelled')

    def test_cancel_single_accepted_goal_on_handoff_releases_orphan_owner(self):
        a = self.submit()
        self.state.event(self.event(a, 'tracking'))
        b = self.submit('receipt-lost')
        self.state.cancel('task-owner', b['goal_id'], 'fence_unknown_goal_on_handoff')
        self.assertIsNone(self.state.owner_id)
        self.assertIsNone(self.state.active_id)
        self.assertIsNone(self.state.pending_id)
        self.assertEqual(self.state.records['a']['status'], 'superseded')
        self.assertFalse(self.state.submit(self.request('receipt-lost'), self.clock.ns)['accepted'])
        self.assertFalse(self.state.event(self.event(b, 'tracking')))
        self.assertTrue(self.state.submit(self.request('c', owner_id='new-task'), self.clock.ns)['accepted'])

    def test_cancel_unknown_receipt_does_not_release_active_owner(self):
        a = self.submit()
        self.state.event(self.event(a, 'tracking'))
        self.assertFalse(self.state.cancel('task-owner', 'not-yet-accepted', 'fence unknown'))
        self.assertEqual(self.state.owner_id, 'task-owner')
        self.assertEqual(self.state.active_id, 'a')
        self.assertEqual(self.state.records['a']['status'], 'tracking')
        self.assertEqual(self.state.submit(self.request('not-yet-accepted'), self.clock.ns)['error'],
                         'cancelled_before_acceptance')
        self.assertTrue(self.state.submit(self.request('b', owner_id='new-task'), self.clock.ns)['accepted'])

    def test_foreign_cancelall_cannot_release_current_owner(self):
        self.submit()
        self.state.cancel('another-owner', '', 'foreign cancellation')
        self.assertEqual(self.state.owner_id, 'task-owner')
        self.assertEqual(self.state.records['a']['status'], 'accepted')
        self.assertEqual(self.state.pending_id, 'a')

    def test_manual_takeover_cancels_known_requests_without_epoch_permit_after_release(self):
        a = self.submit()
        late = self.request('late-old-model')
        self.state.update_bridge(dict(boot_id='sdk-one', control_epoch=72, ready=False,
                                      manual_latched=True, remote_active=True))
        self.assertIsNone(self.state.owner_id)
        self.assertEqual(self.state.records['a']['status'], 'cancelled')
        self.assertEqual(self.state.submit(late, self.clock.ns)['error'], 'manual_takeover')
        self.assertFalse(self.state.event(self.event(a, 'tracking')))
        self.state.update_bridge(dict(boot_id='sdk-one', control_epoch=73, ready=True,
                                      manual_latched=False, remote_active=False))
        self.assertTrue(self.state.submit(late, self.clock.ns)['accepted'])
        self.assertFalse(self.state.submit(self.request('a'), self.clock.ns)['accepted'])

    def test_actual_coordinate_reset_cancels_existing_without_session_admission_gate(self):
        a = self.submit()
        late = self.request('late-old-model')
        self.state.reset('localization_restarted')
        self.assertIsNone(self.state.owner_id)
        self.assertEqual(self.state.records['a']['status'], 'cancelled')
        self.assertFalse(self.state.event(self.event(a, 'tracking')))
        self.assertTrue(self.state.submit(late, self.clock.ns)['accepted'])

    def test_invalidation_keeps_request_tombstones_without_owner_tombstones(self):
        a = self.submit()
        self.state.cancel('closed-task', '', 'cancel currently known only')
        self.state.invalidate('operator_pause')
        self.assertIsNone(self.state.owner_id)
        self.assertIsNone(self.state.active_id)
        self.assertIsNone(self.state.pending_id)
        self.assertFalse(self.state.submit(self.request(), self.clock.ns)['accepted'])
        self.assertFalse(self.state.event(self.event(a, 'tracking')))
        self.assertTrue(self.state.submit(self.request('future', owner_id='closed-task'), self.clock.ns)['accepted'])

    def test_accepted_goal_expires_without_planner_acknowledgement(self):
        a = self.submit()
        generation = self.state.generation
        self.clock.advance(3)
        self.assertFalse(self.state.expire_pending())
        self.clock.advance(.01)
        self.assertTrue(self.state.expire_pending())
        self.assertEqual(self.state.records['a']['status'], 'failed')
        self.assertEqual(self.state.records['a']['reason'], 'navigation_ack_timeout')
        self.assertGreater(self.state.generation, generation)
        self.assertFalse(self.state.event(self.event(a, 'tracking')))
        self.assertFalse(self.state.expire_pending())

    def test_planning_has_separate_timeout_and_stops_old_active_path(self):
        a = self.submit('a')
        self.state.event(self.event(a, 'tracking'))
        b = self.submit('b')
        self.state.event(self.event(b, 'planning'))
        self.clock.advance(4)
        self.assertFalse(self.state.expire_pending())
        self.clock.advance(27)
        self.assertTrue(self.state.expire_pending())
        self.assertEqual(self.state.records['b']['reason'], 'planning_timeout')
        self.assertIsNone(self.state.active_id)
        self.assertIsNone(self.state.pending_id)

    def test_planned_path_requires_tracker_acknowledgement(self):
        a = self.submit()
        self.state.event(self.event(a, 'planned'))
        self.clock.advance(3.01)
        self.assertTrue(self.state.expire_pending())
        self.assertEqual(self.state.records['a']['reason'], 'navigation_ack_timeout')

    def test_active_tracking_is_not_expired_while_api_is_disconnected(self):
        a = self.submit()
        self.state.event(self.event(a, 'tracking'))
        self.clock.advance(500)
        self.assertFalse(self.state.expire_pending())
        self.assertEqual(self.state.active_id, 'a')
        self.assertEqual(self.state.records['a']['status'], 'tracking')

    def test_invalid_grid_origins_dimensions_and_timestamps_leave_observation_unchanged(self):
        before = (self.state.observation_stamp_ns, self.state.grid_received)
        for changes in [(1, 1, .1, math.inf, 0, [100], self.clock.ns+1),
                        (1, 1, .1, 0, math.nan, [100], self.clock.ns+1),
                        (0, 1, .1, 0, 0, [], self.clock.ns+1),
                        (-1, 1, .1, 0, 0, [], self.clock.ns+1),
                        (1, 1, .1, 0, 0, [100], 0),
                        (1000000000, 1000000000, .1, 0, 0, [], self.clock.ns+1)]:
            with self.subTest(parameters=changes):
                self.assertFalse(self.state.update_grid(*changes))
                self.assertEqual((self.state.observation_stamp_ns, self.state.grid_received), before)

    def test_latest_goal_marker_retained_after_arrival_and_cleared_on_reset(self):
        a = self.submit()
        self.state.event(self.event(a, 'reached'))
        state = self.state.state(self.clock.ns)
        self.assertIsNone(state['active_goal'])
        self.assertIsNone(state['pending_goal'])
        self.assertEqual(state['last_goal']['goal_id'], 'a')
        self.assertEqual(state['last_goal']['status'], 'reached')
        self.assertEqual(self.state.latest_goal_id, 'a')
        self.state.reset('new localization')
        self.assertIsNone(self.state.state()['last_goal'])

    def test_active_path_distance_uses_progress_in_metres(self):
        a = self.submit()
        self.state.planned_path = [(0, 0), (3, 0), (3, 4)]
        self.state.event(self.event(a, 'tracking', progress=2))
        distances = self.state.state(self.clock.ns)['distances']
        self.assertAlmostEqual(distances['active_path_total_m'], 7)
        self.assertAlmostEqual(distances['active_path_remaining_m'], 5)
        self.state.event(self.event(a, 'tracking', progress=100))
        self.assertEqual(self.state.state()['distances']['active_path_remaining_m'], 0)


class ObservationBookkeeping(unittest.TestCase):
    def test_history_count_tracks_empty_equal_stamp_and_rejects_bad_updates(self):
        state = FusionState(Clock())
        self.assertTrue(state.update_history(5, 10))
        self.assertTrue(state.update_history(7, 10))      # equal stamp: window moved
        self.assertEqual(state.state()['history']['active_columns'], 7)
        self.assertFalse(state.update_history(3, 9))      # older source
        self.assertTrue(state.update_history(0, 0 + 10))  # empty snapshot clears
        self.assertEqual(state.history_count, 0)
        for count, stamp in ((1000001, 11), (-1, 11), (1, 0), (True, 11)):
            with self.subTest(count=count, stamp=stamp):
                self.assertFalse(state.update_history(count, stamp))

    def test_grid_update_records_freshness_without_holding_cells(self):
        clock = Clock()
        state = FusionState(clock)
        self.assertTrue(state.update_grid(505, 505, .1, -25, -25, [0] * (505 * 505), clock.ns))
        self.assertEqual(state.observation_stamp_ns, clock.ns)
        self.assertFalse(hasattr(state, 'cells'))
        self.assertFalse(hasattr(state, 'current_grid'))


if __name__ == '__main__':
    unittest.main()
