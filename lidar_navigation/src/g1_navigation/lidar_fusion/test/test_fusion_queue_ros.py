"""Fusion queue typed-service transport with synthetic observations only.

RUN_ROS_FUSION_TESTS=1 ROS_DOMAIN_ID=189 ROS_LOCALHOST_ONLY=1.
No planner, native SDK, sensors, or actuator publisher is started.
"""
import json
import os
import time
import unittest

import test_ros_contract as contract

if contract.ROS_READY:
    from plan_interfaces.msg import NavigationEvent
    from plan_interfaces.srv import ManageFusionWaypointQueue
    from std_srvs.srv import Trigger


class FusionQueueRos(contract.RosContract):
    test_goal_identity_idempotence_manual_mapping_and_explicit_resume = None
    __unittest_skip__ = not (contract.ROS_READY and os.getenv('RUN_ROS_FUSION_TESTS') == '1')
    __unittest_skip_why__ = 'requires built overlay and explicit isolated-test opt-in'

    def setUp(self):
        super().setUp()
        self.queue_client = self.fixture.create_client(ManageFusionWaypointQueue, '/g1/navigation/manage_queue_v2')
        self.legacy_queue_client = self.fixture.create_client(ManageFusionWaypointQueue, '/g1/navigation/manage_queue')

    def manage(self, request_id, operation, waypoint_id='', legacy=False, **extra):
        request = ManageFusionWaypointQueue.Request()
        request.owner_id, request.request_id = 'contract-task', request_id
        request.map_session_id = self.states[-1]['map_session_id']
        request.control_epoch = self.epoch
        request.operation, request.waypoint_id = operation, waypoint_id
        request.x, request.y, request.yaw, request.has_yaw = 2., 1., 0., False
        request.reason = 'isolated fusion queue test'
        for name, value in extra.items():
            setattr(request, name, value)
        response = self.call(self.legacy_queue_client if legacy else self.queue_client, request)
        return response, json.loads(response.result_json)

    def event(self, goal, state='reached'):
        event = NavigationEvent()
        event.header.frame_id = 'map'
        event.header.stamp = self.fixture.get_clock().now().to_msg()
        for name in ('map_session_id', 'goal_id', 'generation', 'control_epoch'):
            setattr(event, name, getattr(goal, name))
        event.state, event.reason = state, 'fixture event'
        self.event_pub.publish(event)

    def test_queue_edits_keep_active_identity_and_arrival_advances_existing_goal_chain(self):
        response, _ = self.manage('final-request', 2, 'final')
        self.assertTrue(response.accepted, response.result_json)
        self.until(lambda: self.goals and self.goals[-1].goal_id == 'final-request')
        response, _ = self.manage('a-request', 1, 'a')
        self.assertTrue(response.accepted, response.result_json)
        self.until(lambda: self.goals[-1].goal_id == 'a-request')
        original = self.goals[-1]
        count = len(self.goals)
        self.assertTrue(self.manage('b-request', 1, 'b')[0].accepted)
        self.assertTrue(self.manage('x-request', 1, 'x', before_id='b')[0].accepted)
        self.assertTrue(self.manage('remove-request', 3, ids=['b'])[0].accepted)
        self.assertTrue(self.manage('remove-request', 3, ids=['b'])[0].accepted)
        time.sleep(.12)
        self.assertEqual(len(self.goals), count, 'editing only pending points republished active motion')
        self.assertEqual(self.query('b-request')['status'], 'cancelled')
        self.assertTrue(self.manage('remove-a-request', 3, ids=['a'])[0].accepted)
        self.until(lambda: self.goals[-1].goal_id == 'x-request')
        inserted = self.goals[-1]
        self.assertGreater(inserted.generation, original.generation)
        self.until(lambda: self.controls and self.controls[-1].generation == inserted.generation
                   and self.controls[-1].discard_previous_path)
        control_count = len(self.controls)
        self.until(lambda: len(self.controls) >= control_count + 2)
        self.assertTrue(all(control.discard_previous_path for control in self.controls[control_count:]
                            if control.generation == inserted.generation), 'discard fence was only a lossy heartbeat pulse')
        self.event(original)
        time.sleep(.1)
        self.assertEqual(self.goals[-1].goal_id, 'x-request')
        self.event(inserted)
        self.until(lambda: self.goals[-1].goal_id == 'final-request')
        self.assertEqual(self.query('x-request')['status'], 'reached')
        self.assertEqual(self.query('final-request')['status'], 'accepted')
        self.event(self.goals[-1])
        self.until(lambda: self.states[-1]['waypoint_queue']['completed'])
        self.assertEqual(self.query('final-request')['status'], 'reached')

    def test_same_destination_with_new_request_clears_old_route_and_late_arrival_is_fenced(self):
        self.assertTrue(self.manage('final-request', 2, 'final', legacy=True)[0].accepted)
        self.assertTrue(self.manage('a-request', 1, 'a')[0].accepted)
        self.until(lambda: self.goals and self.goals[-1].goal_id == 'a-request')
        old = self.goals[-1]
        self.assertTrue(self.manage('b-request', 1, 'b')[0].accepted)
        response, result = self.manage('new-final-request', 2, 'final', legacy=True)
        self.assertTrue(response.accepted, response.result_json)
        self.assertEqual(result['waypoint_queue']['intermediates'], [])
        self.until(lambda: self.goals[-1].goal_id == 'new-final-request')
        self.assertGreater(self.goals[-1].generation, old.generation)
        self.event(old)
        time.sleep(.1)
        self.assertEqual(self.goals[-1].goal_id, 'new-final-request')
        for goal_id in ('a-request', 'b-request', 'final-request'):
            self.assertEqual(self.query(goal_id)['status'], 'superseded')
        count = len(self.goals)
        self.assertTrue(self.manage('new-final-request', 2, 'final')[0].accepted)
        time.sleep(.1)
        self.assertEqual(len(self.goals), count, 'same request retry restarted the route')

    def test_no_final_stages_without_motion_and_pause_cancels_entire_queue(self):
        response, result = self.manage('stage-request', 1, 'stage')
        self.assertTrue(response.accepted, response.result_json)
        self.assertEqual(result['status'], 'queued')
        time.sleep(.1)
        self.assertEqual(self.goals, [])
        self.assertTrue(self.manage('final-request', 2, 'final')[0].accepted)
        self.until(lambda: self.goals and self.goals[-1].goal_id == 'final-request')
        self.assertEqual(self.query('stage-request')['status'], 'superseded')
        self.assertTrue(self.manage('a-request', 1, 'a')[0].accepted)
        self.until(lambda: self.goals[-1].goal_id == 'a-request')
        response = self.call(self.pause_client, Trigger.Request())
        self.assertTrue(response.success)
        self.until(lambda: self.states[-1]['operator_paused'])
        self.assertEqual(self.states[-1]['waypoint_queue']['intermediates'], [])
        self.assertFalse(self.states[-1]['waypoint_queue']['has_final'])
        self.assertEqual(self.query('a-request')['status'], 'cancelled')
        self.assertEqual(self.query('final-request')['status'], 'cancelled')
        self.assertFalse(self.manage('late', 2, 'late')[0].accepted)

    def test_legacy_queue_replacement_sets_persistent_discard_but_pure_single_update_does_not(self):
        self.assertTrue(self.submit('single-a').accepted)
        self.until(lambda: self.goals and self.goals[-1].goal_id == 'single-a')
        self.assertTrue(self.submit('single-b', x=3.).accepted)
        self.until(lambda: self.goals[-1].goal_id == 'single-b')
        plain = self.goals[-1]
        self.until(lambda: self.controls and self.controls[-1].generation == plain.generation)
        self.assertFalse(self.controls[-1].discard_previous_path)
        self.assertTrue(self.manage('middle-request', 1, 'middle')[0].accepted)
        self.until(lambda: self.goals[-1].goal_id == 'middle-request')
        self.assertTrue(self.submit('single-c', x=4.).accepted)
        self.until(lambda: self.goals[-1].goal_id == 'single-c')
        replacement = self.goals[-1]
        self.until(lambda: self.controls[-1].generation == replacement.generation)
        self.assertTrue(self.controls[-1].discard_previous_path)
        count = len(self.controls)
        self.until(lambda: len(self.controls) >= count + 2)
        self.assertTrue(all(control.discard_previous_path for control in self.controls[count:]
                            if control.generation == replacement.generation))
        self.assertEqual(self.query('middle-request')['status'], 'superseded')
        self.assertEqual(self.query('single-b')['status'], 'superseded')
        self.until(lambda: not self.states[-1]['waypoint_queue']['has_final'])
        self.assertEqual(self.states[-1]['waypoint_queue']['intermediates'], [])

    def test_preserve_choice_keeps_active_intermediate_identity_and_queries_new_final_progress(self):
        self.assertTrue(ManageFusionWaypointQueue.Request().clear_intermediates)
        self.assertTrue(self.manage('final-request', 2, 'final')[0].accepted)
        self.assertTrue(self.manage('a-request', 1, 'a')[0].accepted)
        self.assertTrue(self.manage('b-request', 1, 'b')[0].accepted)
        self.until(lambda: self.goals and self.goals[-1].goal_id == 'a-request')
        active = self.goals[-1]
        self.event(active, 'tracking')
        self.until(lambda: self.query('a-request')['status'] == 'tracking')
        count = len(self.goals)
        control_count = len(self.controls)
        response, result = self.manage('new-final-request', 2, 'final', clear_intermediates=False, x=7.)
        self.assertTrue(response.accepted, response.result_json)
        self.assertFalse(result['clear_intermediates'])
        self.assertEqual(result['status'], 'queued')
        self.assertEqual([point['waypoint_id'] for point in result['waypoint_queue']['intermediates']], ['a', 'b'])
        time.sleep(.12)
        self.assertEqual(len(self.goals), count, 'preserving active middle point republished a motion target')
        self.assertTrue(all(control.enabled and control.generation == active.generation
                            for control in self.controls[control_count:]), 'preserving future route interrupted current control')
        self.assertEqual(self.query('a-request')['status'], 'tracking')
        self.assertEqual(self.query('a-request')['generation'], active.generation)
        self.assertEqual(self.query('final-request')['status'], 'superseded')
        conflict, _ = self.manage('new-final-request', 2, 'final', clear_intermediates=True, x=7.)
        self.assertFalse(conflict.accepted, 'clear choice was missing from request deduplication')
        self.event(active)
        self.until(lambda: self.goals[-1].goal_id == 'b-request')
        self.event(self.goals[-1])
        self.until(lambda: self.goals[-1].goal_id == 'new-final-request')
        self.assertEqual(self.query('new-final-request')['status'], 'accepted')
        final_generation = self.goals[-1].generation
        self.assertTrue(self.manage('same-final-request', 2, 'final', clear_intermediates=False, x=7.)[0].accepted)
        self.until(lambda: self.goals[-1].goal_id == 'same-final-request')
        self.assertGreater(self.goals[-1].generation, final_generation)

    def test_preserve_choice_starts_staged_points_and_conflicting_id_is_atomic(self):
        self.assertTrue(self.manage('a-request', 1, 'a')[0].accepted)
        self.assertTrue(self.manage('b-request', 1, 'b')[0].accepted)
        response, result = self.manage('final-request', 2, 'final', clear_intermediates=False)
        self.assertTrue(response.accepted, response.result_json)
        self.until(lambda: self.goals and self.goals[-1].goal_id == 'a-request')
        count = len(self.goals)
        response, rejected = self.manage('conflict-request', 2, 'a', clear_intermediates=False)
        self.assertFalse(response.accepted)
        self.assertEqual(rejected['error'], 'duplicate_waypoint_id')
        self.assertEqual(len(self.goals), count)
        response, result = self.manage('clear-request', 2, 'a', clear_intermediates=True)
        self.assertTrue(response.accepted, response.result_json)
        self.assertEqual(result['waypoint_queue']['intermediates'], [])
        self.until(lambda: self.goals[-1].goal_id == 'clear-request')
        self.assertEqual(self.query('a-request')['status'], 'superseded')

    def test_append_promotes_running_final_without_republishing_motion_then_advances_once(self):
        self.assertTrue(self.manage('old-final-request', 2, 'old-final')[0].accepted)
        self.until(lambda: self.goals and self.goals[-1].goal_id == 'old-final-request')
        active = self.goals[-1]
        self.event(active, 'tracking')
        self.until(lambda: self.query('old-final-request')['status'] == 'tracking')
        goal_count, control_count = len(self.goals), len(self.controls)

        response, result = self.manage('appended-request', 5, 'new-final', x=7.)
        self.assertTrue(response.accepted, response.result_json)
        queue = result['waypoint_queue']
        self.assertEqual([point['waypoint_id'] for point in queue['intermediates']], ['old-final'])
        self.assertEqual(queue['intermediates'][0]['goal_id'], active.goal_id)
        self.assertEqual(queue['active_goal_id'], active.goal_id)
        self.assertEqual(queue['final_goal']['goal_id'], 'appended-request')
        self.assertTrue(self.manage('appended-request', 5, 'new-final', x=7.)[0].accepted)
        time.sleep(.12)
        self.assertEqual(len(self.goals), goal_count, 'appending or replaying republished current motion')
        self.assertTrue(all(control.enabled and control.generation == active.generation
                            for control in self.controls[control_count:]), 'appending interrupted current control')
        self.assertEqual(self.query('old-final-request')['status'], 'tracking')
        self.assertEqual(self.query('old-final-request')['generation'], active.generation)

        self.event(active)
        self.until(lambda: self.goals[-1].goal_id == 'appended-request')
        self.assertEqual(len(self.goals), goal_count + 1)
        self.assertEqual(self.query('old-final-request')['status'], 'reached')
        self.assertEqual(self.query('appended-request')['status'], 'accepted')
        self.event(self.goals[-1])
        self.until(lambda: self.states[-1]['waypoint_queue']['completed'])
        self.assertEqual(self.query('appended-request')['status'], 'reached')


if __name__ == '__main__':
    unittest.main()
