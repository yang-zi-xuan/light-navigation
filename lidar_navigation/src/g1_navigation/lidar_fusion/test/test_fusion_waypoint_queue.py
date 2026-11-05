"""Queue edits exercise the actual fusion admission/event state, without ROS."""
import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lidar_fusion.core import FusionState


class FusionWaypointQueueTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.state = FusionState(lambda: self.now)
        self.state.update_bridge(dict(boot_id='sdk', control_epoch=71, ready=True,
                                      manual_latched=False, remote_active=False))
        self.state.update_pose(0., 0., 0., int(self.now * 1e9))
        self.state.update_grid(2, 2, .1, 0., 0., [0, 0, -1, 100], int(self.now * 1e9))
        self.state.update_lio(True)

    def request(self, request_id, operation, waypoint_id='', **extra):
        result = dict(owner_id='owner', request_id=request_id, map_session_id=self.state.session_id,
                      control_epoch=71, operation=operation, waypoint_id=waypoint_id,
                      x=2., y=1., has_yaw=False, yaw=0., before_id='', ids=[], reason='queue test')
        result.update(extra)
        return result

    def manage(self, request_id, operation, waypoint_id='', **extra):
        result = self.state.manage_queue(self.request(request_id, operation, waypoint_id, **extra), int(self.now * 1e9))
        self.assertTrue(result.get('accepted'), result)
        return result

    def active(self):
        return self.state.pending_id or self.state.active_id

    def reach(self, goal_id=None):
        goal_id = goal_id or self.active()
        record = self.state.records[goal_id]
        event = dict(record, state='reached', reason='fixture reached')
        self.assertTrue(self.state.event(event), event)

    def route(self):
        self.manage('final-request', 2, 'final')
        self.state.take_queue_dispatches()
        self.manage('a-request', 1, 'a')
        self.state.take_queue_dispatches()
        self.manage('b-request', 1, 'b')
        self.state.take_queue_dispatches()

    def test_intermediates_without_final_are_staged_and_setting_final_clears_them(self):
        result = self.manage('stage-request', 1, 'stage')
        self.assertEqual(result['status'], 'queued')
        self.assertIsNone(self.active())
        self.assertEqual(self.state.take_queue_dispatches(), [])
        self.manage('final-request', 2, 'final')
        self.assertEqual(self.active(), 'final-request')
        self.assertEqual(self.state.query('stage-request')['status'], 'superseded')
        self.assertEqual(self.state.waypoint_queue.intermediates, [])

    def test_ordered_arrival_consumes_once_and_releases_owner_only_after_final(self):
        self.route()
        first = dict(self.state.records['a-request'])
        self.assertEqual(self.active(), 'a-request')
        self.reach()
        self.assertEqual(self.active(), 'b-request')
        self.assertEqual(self.state.owner_id, 'owner')
        self.assertFalse(self.state.event(dict(first, state='reached')))
        self.reach()
        self.assertEqual(self.active(), 'final-request')
        self.reach()
        self.assertIsNone(self.active())
        self.assertTrue(self.state.waypoint_queue.completed)
        self.assertIsNone(self.state.owner_id)
        self.assertEqual(self.state.query('final-request')['status'], 'reached')

    def test_pending_insert_and_delete_do_not_interrupt_active_execution(self):
        self.route()
        generation = self.state.generation
        self.assertEqual(self.state.discard_path_generation, generation)
        self.manage('x-request', 1, 'x', before_id='b')
        self.assertEqual([point['waypoint_id'] for point in self.state.waypoint_queue.intermediates], ['a', 'x', 'b'])
        self.manage('remove-request', 3, ids=['b'])
        self.assertEqual(self.state.generation, generation)
        self.assertEqual(self.state.discard_path_generation, generation)
        self.assertEqual(self.active(), 'a-request')
        self.assertEqual(self.state.take_queue_dispatches(), [])
        self.assertEqual(self.state.query('b-request')['status'], 'cancelled')

    def test_insert_before_active_preempts_and_old_arrival_cannot_skip_inserted_point(self):
        self.route()
        old = dict(self.state.records['a-request'])
        self.manage('x-request', 1, 'x', before_id='a')
        self.assertEqual(self.active(), 'x-request')
        self.assertEqual(self.state.query('a-request')['status'], 'queued')
        self.assertFalse(self.state.event(dict(old, state='reached')))
        self.reach()
        self.assertEqual(self.active(), 'a-request')
        self.assertGreater(self.state.records['a-request']['generation'], old['generation'])
        # The current point is routed by ID; generation metadata is no permit.
        self.assertTrue(self.state.event(dict(old, state='tracking')))

    def test_remove_active_advances_and_rejects_stale_feedback(self):
        self.route()
        old = dict(self.state.records['a-request'])
        self.manage('remove-request', 3, ids=['a'])
        self.assertEqual(self.active(), 'b-request')
        self.assertEqual(self.state.query('a-request')['status'], 'cancelled')
        self.assertFalse(self.state.event(dict(old, state='reached')))
        self.assertGreater(self.state.generation, old['generation'])

    def test_batch_remove_is_atomic_and_cannot_delete_final(self):
        self.route()
        before = self.state.waypoint_queue.snapshot(self.state.records)
        for ids in (['a', 'missing'], ['a', 'final'], ['a', 'a']):
            result = self.state.manage_queue(self.request('bad-' + '-'.join(ids), 3, ids=ids))
            self.assertFalse(result['accepted'], result)
            self.assertEqual(self.state.waypoint_queue.snapshot(self.state.records), before)

    def test_new_final_same_id_and_coordinates_clears_old_intermediates_and_uses_new_generation(self):
        self.route()
        previous = dict(self.state.records['a-request'])
        self.manage('new-final-request', 2, 'final')
        self.assertEqual(self.state.waypoint_queue.intermediates, [])
        self.assertEqual(self.active(), 'new-final-request')
        self.assertGreater(self.state.generation, previous['generation'])
        for request_id in ('a-request', 'b-request', 'final-request'):
            self.assertEqual(self.state.query(request_id)['status'], 'superseded')
        self.assertFalse(self.state.event(dict(previous, state='reached')))
        generation = self.state.generation
        self.manage('newer-final-request', 2, 'final')
        self.assertGreater(self.state.generation, generation)

    def test_preserving_intermediates_replaces_only_final_without_interrupting_active_path(self):
        self.route()
        record = dict(self.state.records['a-request'])
        self.assertTrue(self.state.event(dict(record, state='tracking', progress=.75)))
        self.state.planned_path = [(0., 0.), (2., 1.)]
        generation = self.state.generation
        result = self.manage('new-final-request', 2, 'final', x=7., clear_intermediates=False)
        self.assertFalse(result['clear_intermediates'])
        self.assertEqual(result['status'], 'queued')
        self.assertEqual(self.active(), 'a-request')
        self.assertEqual(self.state.generation, generation)
        self.assertEqual(self.state.planned_path, [(0., 0.), (2., 1.)])
        self.assertEqual(self.state.take_queue_dispatches(), [])
        self.assertEqual([point['waypoint_id'] for point in self.state.waypoint_queue.intermediates], ['a', 'b'])
        self.assertEqual(self.state.query('a-request')['status'], 'tracking')
        self.assertEqual(self.state.query('a-request')['generation'], record['generation'])
        self.assertEqual(self.state.query('final-request')['status'], 'superseded')
        self.reach('a-request')
        self.assertEqual(self.active(), 'b-request')
        self.reach('b-request')
        self.assertEqual(self.active(), 'new-final-request')
        self.assertEqual(self.state.query('new-final-request')['status'], 'accepted')
        self.assertEqual(self.state.discard_path_generation, self.state.generation)

    def test_preserving_staged_intermediates_can_start_queue_when_final_is_first_set(self):
        self.manage('a-request', 1, 'a')
        self.manage('b-request', 1, 'b')
        self.assertIsNone(self.active())
        result = self.manage('final-request', 2, 'final', clear_intermediates=False)
        self.assertEqual(result['status'], 'queued')
        self.assertEqual(self.active(), 'a-request')
        self.assertEqual([point['waypoint_id'] for point in self.state.waypoint_queue.intermediates], ['a', 'b'])
        self.assertEqual(self.state.take_queue_dispatches()[0]['goal_id'], 'a-request')

    def test_appending_final_keeps_the_active_destination_and_trajectory_until_it_is_reached(self):
        self.manage('old-final-request', 2, 'old-final', x=10., has_yaw=True, yaw=.5)
        self.state.take_queue_dispatches()
        record = dict(self.state.records['old-final-request'])
        self.assertTrue(self.state.event(dict(record, state='tracking', progress=4.)))
        self.state.planned_path = [(0., 0.), (10., 1.)]
        before = (self.state.generation, self.state.discard_path_generation)
        old_point = copy.deepcopy(self.state.waypoint_queue.final)

        result = self.manage('appended-request', 5, 'new-final', x=20.)

        self.assertEqual(result['operation'], 5)
        self.assertEqual(result['status'], 'queued')
        self.assertEqual(self.state.waypoint_queue.intermediates, [old_point])
        self.assertEqual(self.state.waypoint_queue.final['goal_id'], 'appended-request')
        self.assertEqual(self.active(), 'old-final-request')
        self.assertEqual((self.state.generation, self.state.discard_path_generation), before)
        self.assertEqual(self.state.planned_path, [(0., 0.), (10., 1.)])
        self.assertEqual(self.state.take_queue_dispatches(), [])
        self.assertEqual(self.state.query('old-final-request')['status'], 'tracking')
        self.assertEqual(self.state.query('old-final-request')['progress'], 4.)
        self.assertEqual(self.state.query('old-final-request')['generation'], record['generation'])

        self.reach('old-final-request')
        self.assertEqual(self.active(), 'appended-request')
        self.assertEqual([p['goal_id'] for p in self.state.take_queue_dispatches()], ['appended-request'])
        self.assertEqual(self.state.query('old-final-request')['status'], 'reached')
        self.reach('appended-request')
        self.assertTrue(self.state.waypoint_queue.completed)
        self.assertIsNone(self.active())

    def test_appending_to_a_legacy_single_goal_adopts_its_identity_without_redispatch(self):
        record = self.state.submit(dict(owner_id='owner', goal_id='legacy', x=10., y=0.,
                                      has_yaw=False, yaw=0.), int(self.now * 1e9))
        self.assertTrue(record['accepted'])
        self.assertTrue(self.state.event(dict(record, state='tracking', progress=2.)))
        self.state.planned_path = [(0., 0.), (10., 0.)]
        generation = self.state.generation

        self.manage('appended-request', 5, 'new-final', x=20.)

        self.assertEqual(self.state.waypoint_queue.intermediates[0]['goal_id'], 'legacy')
        self.assertEqual(self.state.waypoint_queue.intermediates[0]['waypoint_id'], 'legacy')
        self.assertTrue(self.state.query('legacy')['queue_managed'])
        self.assertEqual(self.state.query('legacy')['status'], 'tracking')
        self.assertEqual(self.state.generation, generation)
        self.assertEqual(self.state.planned_path, [(0., 0.), (10., 0.)])
        self.assertEqual(self.state.take_queue_dispatches(), [])
        self.reach('legacy')
        self.assertEqual(self.active(), 'appended-request')

    def test_appending_preserves_existing_intermediate_order_then_the_old_destination(self):
        self.route()
        self.manage('appended-request', 5, 'new-final', x=20.)
        self.assertEqual([p['waypoint_id'] for p in self.state.waypoint_queue.intermediates],
                         ['a', 'b', 'final'])
        self.assertEqual(self.state.take_queue_dispatches(), [])
        self.assertEqual(self.state.query('final-request')['status'], 'queued')
        for expected in ('a-request', 'b-request', 'final-request', 'appended-request'):
            self.assertEqual(self.active(), expected)
            self.reach(expected)
        self.assertTrue(self.state.waypoint_queue.completed)

    def test_append_capacity_and_retained_id_conflicts_are_atomic(self):
        self.route()
        self.manage('c-request', 1, 'c')
        self.manage('d-request', 1, 'd')
        self.state.planned_path = [(0., 0.), (2., 1.)]

        def unchanged_state():
            return copy.deepcopy((self.state.waypoint_queue.snapshot(self.state.records),
                self.state.records, self.state.queue_requests, self.state.active_id, self.state.pending_id,
                self.state.generation, self.state.discard_path_generation, self.state.planned_path,
                self.state.queue_dispatches, self.state.latest_goal_id, self.state.owner_id, self.state.reason))

        before = unchanged_state()
        for request_id, waypoint_id, error in (
                ('overflow', 'new-final', 'intermediate_capacity'),
                ('duplicate-mid', 'a', 'duplicate_waypoint_id'),
                ('duplicate-final', 'final', 'duplicate_waypoint_id')):
            result = self.state.manage_queue(self.request(request_id, 5, waypoint_id))
            self.assertFalse(result['accepted'])
            self.assertEqual(result['error'], error)
            self.assertEqual(unchanged_state(), before)

    def test_append_reaches_four_intermediates_then_rejects_a_fifth(self):
        self.route()
        self.manage('appended-request', 5, 'new-final')
        self.manage('appended-again', 5, 'newest-final')
        self.assertEqual([p['waypoint_id'] for p in self.state.waypoint_queue.intermediates],
                         ['a', 'b', 'final', 'new-final'])
        before = self.state.waypoint_queue.snapshot(self.state.records)
        result = self.state.manage_queue(self.request('overflow', 5, 'overflow-final'))
        self.assertFalse(result['accepted'])
        self.assertEqual(result['error'], 'intermediate_capacity')
        self.assertEqual(self.state.waypoint_queue.snapshot(self.state.records), before)

    def test_append_without_a_final_starts_four_staged_points_without_consuming_capacity(self):
        for name in ('a', 'b', 'c', 'd'):
            self.manage(name + '-request', 1, name)
        self.assertIsNone(self.active())
        self.manage('appended-request', 5, 'new-final')
        self.assertEqual([p['waypoint_id'] for p in self.state.waypoint_queue.intermediates],
                         ['a', 'b', 'c', 'd'])
        self.assertEqual(self.active(), 'a-request')
        self.assertEqual([p['goal_id'] for p in self.state.take_queue_dispatches()], ['a-request'])

    def test_append_to_an_empty_or_completed_queue_starts_only_the_new_destination(self):
        self.manage('first-request', 5, 'destination')
        self.assertEqual(self.active(), 'first-request')
        self.assertEqual(self.state.waypoint_queue.intermediates, [])
        self.reach('first-request')
        self.manage('next-request', 5, 'destination', x=20.)
        self.assertEqual(self.state.waypoint_queue.intermediates, [])
        self.assertEqual(self.state.waypoint_queue.final['goal_id'], 'next-request')
        self.assertEqual(self.active(), 'next-request')
        self.assertEqual(self.state.query('first-request')['status'], 'reached')

    def test_append_request_retry_is_idempotent_and_changed_coordinates_conflict(self):
        self.manage('old-final-request', 2, 'old-final')
        self.state.take_queue_dispatches()
        self.manage('appended-request', 5, 'new-final', x=20.)
        before = self.state.waypoint_queue.snapshot(self.state.records)
        generation = self.state.generation
        self.manage('appended-request', 5, 'new-final', x=20.)
        result = self.state.manage_queue(self.request('appended-request', 5, 'new-final', x=21.))
        self.assertFalse(result['accepted'])
        self.assertEqual(result['error'], 'request_id_conflict')
        self.assertEqual(self.state.waypoint_queue.snapshot(self.state.records), before)
        self.assertEqual(self.state.generation, generation)
        self.assertEqual(self.state.take_queue_dispatches(), [])

    def test_append_uses_existing_coordinate_validation_and_manual_takeover_barrier(self):
        self.manage('old-final-request', 2, 'old-final')
        self.state.take_queue_dispatches()
        before = self.state.waypoint_queue.snapshot(self.state.records)
        for index, extra in enumerate(({'x': float('nan')}, {'y': True}, {'has_yaw': None},
                                       {'waypoint_id': ''}, {'before_id': 'old-final'})):
            request = self.request('invalid-' + str(index), 5, 'new-final')
            request.update(extra)
            result = self.state.manage_queue(request)
            self.assertFalse(result['accepted'])
            self.assertEqual(self.state.waypoint_queue.snapshot(self.state.records), before)
        self.state.update_bridge(dict(boot_id='sdk', control_epoch=72, ready=False,
                                      manual_latched=True, remote_active=True))
        result = self.state.manage_queue(self.request('manual-blocked', 5, 'new-final'))
        self.assertFalse(result['accepted'])
        self.assertEqual(self.state.waypoint_queue.points(), [])
        self.assertEqual(self.state.take_queue_dispatches(), [])

    def test_preserve_rejects_final_id_conflict_atomically_but_clear_can_reuse_removed_mid_id(self):
        self.route()
        before = self.state.waypoint_queue.snapshot(self.state.records)
        result = self.state.manage_queue(self.request('conflict', 2, 'a', clear_intermediates=False))
        self.assertFalse(result['accepted'])
        self.assertEqual(result['error'], 'duplicate_waypoint_id')
        self.assertEqual(self.state.waypoint_queue.snapshot(self.state.records), before)
        self.assertNotIn('conflict', self.state.records)
        self.manage('clear-request', 2, 'a', clear_intermediates=True)
        self.assertEqual(self.active(), 'clear-request')
        self.assertEqual(self.state.waypoint_queue.intermediates, [])

    def test_preserve_without_intermediates_still_replaces_active_final_and_discards_path(self):
        self.manage('final-request', 2, 'final')
        self.state.take_queue_dispatches()
        generation = self.state.generation
        self.manage('same-final-request', 2, 'final', clear_intermediates=False)
        self.assertEqual(self.active(), 'same-final-request')
        self.assertGreater(self.state.generation, generation)
        self.assertEqual(self.state.discard_path_generation, self.state.generation)
        self.assertEqual(self.state.query('final-request')['status'], 'superseded')

    def test_clear_choice_is_part_of_dedup_signature_and_default_true_remains_compatible(self):
        self.route()
        self.manage('keep-request', 2, 'new-final', clear_intermediates=False)
        generation = self.state.generation
        self.manage('keep-request', 2, 'new-final', clear_intermediates=False)
        conflict = self.state.manage_queue(self.request('keep-request', 2, 'new-final', clear_intermediates=True))
        self.assertFalse(conflict['accepted'])
        self.assertEqual(conflict['error'], 'request_id_conflict')
        self.assertEqual(self.state.generation, generation)
        self.assertEqual(len(self.state.waypoint_queue.intermediates), 2)
        self.manage('clear-request', 2, 'last-final')
        generation = self.state.generation
        self.manage('clear-request', 2, 'last-final', clear_intermediates=True)
        self.assertEqual(self.state.generation, generation)

    def test_invalid_clear_choice_does_not_modify_the_queue(self):
        self.route()
        before = self.state.waypoint_queue.snapshot(self.state.records)
        for index, flag in enumerate((0, 1, 'false', None)):
            result = self.state.manage_queue(self.request('bad-flag-' + str(index), 2, 'final', clear_intermediates=flag))
            self.assertFalse(result['accepted'])
            self.assertEqual(result['error'], 'invalid_clear_intermediates')
            self.assertEqual(self.state.waypoint_queue.snapshot(self.state.records), before)

    def test_capacity_and_duplicate_ids_reject_without_changing_active(self):
        self.route()
        self.manage('c-request', 1, 'c')
        self.manage('d-request', 1, 'd')
        before = self.state.waypoint_queue.snapshot(self.state.records)
        for request_id, waypoint_id in [('overflow', 'e'), ('duplicate', 'a')]:
            result = self.state.manage_queue(self.request(request_id, 1, waypoint_id))
            self.assertFalse(result['accepted'])
            self.assertEqual(self.state.waypoint_queue.snapshot(self.state.records), before)

    def test_request_retries_are_idempotent_and_full_parameter_conflicts_are_rejected(self):
        self.route()
        self.state.take_queue_dispatches()
        generation = self.state.generation
        self.manage('a-request', 1, 'a')
        self.assertEqual(self.state.generation, generation)
        self.assertEqual(self.state.take_queue_dispatches(), [])
        for extra in ({'x': 3.}, {'before_id': 'b'}):
            result = self.state.manage_queue(self.request('a-request', 1, 'a', **extra))
            self.assertFalse(result['accepted'])
            self.assertEqual(result['error'], 'request_id_conflict')
        for extra in ({'owner_id': 'different'}, {'control_epoch': 72}, {'map_session_id': 'old'}):
            self.assertTrue(self.state.manage_queue(self.request('a-request', 1, 'a', **extra))['accepted'])

    def test_query_returns_live_progress_and_removed_operation_receipt(self):
        self.route()
        record = self.state.records['a-request']
        self.assertTrue(self.state.event(dict(record, state='tracking', progress=1.25)))
        self.assertEqual(self.state.query('a-request')['status'], 'tracking')
        self.assertEqual(self.state.query('a-request')['progress'], 1.25)
        self.manage('remove-request', 3, ids=['b'])
        self.assertTrue(self.state.query('remove-request')['found'])
        self.assertEqual(self.state.query('remove-request')['status'], 'applied')

    def test_stop_cancels_active_and_all_queued_work(self):
        self.route()
        self.assertTrue(self.state.cancel('owner', '', 'stop'))
        self.assertEqual(self.state.waypoint_queue.points(), [])
        self.assertEqual(self.state.take_queue_dispatches(), [])
        for request_id in ('a-request', 'b-request', 'final-request'):
            self.assertEqual(self.state.query(request_id)['status'], 'cancelled')
        self.assertFalse(self.manage_retry('a-request')['accepted'])

    def manage_retry(self, request_id):
        saved = self.state.queue_requests[request_id]['request']
        return self.state.manage_queue(copy.deepcopy(saved))

    def test_takeover_and_coordinate_reset_clear_queue_without_resuming_on_release(self):
        self.route()
        self.state.update_bridge(dict(boot_id='sdk', control_epoch=72, ready=False,
                                      manual_latched=True, remote_active=True))
        self.assertEqual(self.state.waypoint_queue.points(), [])
        self.state.update_bridge(dict(boot_id='sdk', control_epoch=73, ready=True,
                                      manual_latched=False, remote_active=False))
        self.assertIsNone(self.active())
        self.assertEqual(self.state.take_queue_dispatches(), [])
        self.assertFalse(self.manage_retry('final-request')['accepted'])
        self.state.reset('new session')
        result = self.state.manage_queue(self.request('late', 2, 'late', map_session_id='old'))
        self.assertTrue(result['accepted'])

    def test_planning_failure_cancels_remainder_instead_of_skipping_failed_point(self):
        self.route()
        self.assertTrue(self.state.event(dict(self.state.records['a-request'], state='failed', reason='fixture blocked')))
        self.assertEqual(self.state.query('a-request')['status'], 'failed')
        self.assertEqual(self.state.query('b-request')['status'], 'cancelled')
        self.assertEqual(self.state.waypoint_queue.points(), [])
        self.assertEqual(self.state.take_queue_dispatches(), [])

    def test_legacy_single_target_can_be_wrapped_as_final_without_losing_its_identity(self):
        record = self.state.submit(dict(owner_id='owner', goal_id='legacy', map_session_id=self.state.session_id,
            control_epoch=71, x=10., y=0., has_yaw=False, yaw=0.), int(self.now * 1e9))
        self.assertTrue(record['accepted'])
        self.manage('a-request', 1, 'a')
        self.assertEqual(self.state.waypoint_queue.final['goal_id'], 'legacy')
        self.assertEqual(self.state.query('legacy')['status'], 'queued')
        self.reach()
        self.assertEqual(self.active(), 'legacy')
        self.reach()
        self.assertEqual(self.state.query('legacy')['status'], 'reached')

    def test_legacy_single_target_replacement_clears_every_queue_point(self):
        self.route()
        result = self.state.submit(dict(owner_id='owner', goal_id='legacy', map_session_id=self.state.session_id,
            control_epoch=71, x=10., y=0., has_yaw=False, yaw=0.), int(self.now * 1e9))
        self.assertTrue(result['accepted'])
        self.assertEqual(self.state.waypoint_queue.points(), [])
        self.assertEqual(self.active(), 'legacy')
        self.assertEqual(self.state.discard_path_generation, self.state.generation)
        for request_id in ('a-request', 'b-request', 'final-request'):
            self.assertEqual(self.state.query(request_id)['status'], 'superseded')

    def test_pure_single_replacement_retains_continuous_path_behavior(self):
        request = dict(owner_id='owner', goal_id='first', map_session_id=self.state.session_id,
                       control_epoch=71, x=10., y=0., has_yaw=False, yaw=0.)
        first = self.state.submit(request, int(self.now * 1e9))
        self.assertTrue(first['accepted'])
        self.assertTrue(self.state.event(dict(first, state='tracking', progress=1.)))
        self.state.planned_path = [(0., 0.), (10., 0.)]
        second = self.state.submit(dict(request, goal_id='second', x=12.), int(self.now * 1e9))
        self.assertTrue(second['accepted'])
        self.assertIsNone(self.state.discard_path_generation)
        self.assertEqual(self.state.active_id, 'first')
        self.assertEqual(self.state.planned_path, [(0., 0.), (10., 0.)])

    def test_completed_queue_to_single_does_not_reinstate_discard_or_old_points(self):
        self.manage('final-request', 2, 'final')
        self.reach()
        result = self.state.submit(dict(owner_id='owner', goal_id='single', map_session_id=self.state.session_id,
            control_epoch=71, x=10., y=0., has_yaw=False, yaw=0.), int(self.now * 1e9))
        self.assertTrue(result['accepted'])
        self.assertIsNone(self.state.discard_path_generation)
        self.assertEqual(self.state.waypoint_queue.points(), [])

    def test_new_owner_does_not_revive_completed_final_from_previous_task(self):
        self.manage('final-request', 2, 'final')
        self.reach()
        self.manage('new-stage', 1, 'new', owner_id='new-owner')
        self.assertFalse(self.state.waypoint_queue.final)
        self.assertIsNone(self.active())
        self.assertEqual(self.state.query('final-request')['status'], 'reached')

    def test_owner_and_binding_metadata_do_not_gate_queue_but_bad_insert_is_atomic(self):
        for extra in ({'owner_id': 'foreign'}, {'control_epoch': 70}, {'map_session_id': 'old'}):
            self.setUp()
            self.route()
            self.manage('new-request', 1, 'new', **extra)
        before = self.state.waypoint_queue.snapshot(self.state.records)
        result = self.state.manage_queue(self.request('bad', 1, 'bad', before_id='missing'))
        self.assertFalse(result['accepted'])
        self.assertEqual(self.state.waypoint_queue.snapshot(self.state.records), before)

    def test_cancel_one_scope_preserves_other_owners_points_and_future_requests(self):
        self.manage('final-request', 2, 'final', owner_id='owner-b')
        self.manage('a-request', 1, 'a', owner_id='owner-a')
        self.manage('b-request', 1, 'b', owner_id='owner-b')
        self.assertTrue(self.state.cancel('owner-a', '', 'stop only a'))
        self.assertEqual([p['waypoint_id'] for p in self.state.waypoint_queue.points()], ['b', 'final'])
        self.assertEqual(self.active(), 'b-request')
        self.assertEqual(self.state.query('a-request')['status'], 'cancelled')
        self.assertFalse(self.manage_retry('a-request')['accepted'])
        self.manage('future-a', 1, 'new-a', owner_id='owner-a')


if __name__ == '__main__':
    unittest.main()
