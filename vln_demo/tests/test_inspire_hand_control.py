"""RH56DFQ control policy against an observable fake hand, without serial or DDS."""
import copy
from pathlib import Path
import tempfile
import threading
import time
import unittest

from agent_harness.inspire_hand_control import InspireHandController
from agent_harness.inspire_hand_protocol import InspireHandError


class FakeHand:
    """A hand that can acknowledge writes without physically following them."""

    def __init__(self, *, follows=True):
        self.follows = follows
        self.data = {
            'hand_id': 1,
            'positions': [1000] * 6,
            'angle_targets': [1000] * 6,
            'force_limits': [500] * 6,
            'speed_settings': [500] * 6,
            'force_actual_raw': [0] * 6,
            'errors': [0] * 6,
            'statuses': [0] * 6,
            'temperatures_c': [25] * 6,
        }
        self.events = []
        self.angle_written = threading.Event()
        self.online = True
        self.angle_error = None
        self.angle_callback = None
        self.motion_status = 2
        self.position_jitter = 0
        self.jitter_sign = 1
        self.lock = threading.Lock()

    def read_state(self):
        with self.lock:
            self.events.append(('read',))
            if not self.online:
                raise InspireHandError('serial_disconnected')
            snapshot = copy.deepcopy(self.data)
            if self.position_jitter and self.angle_written.is_set():
                offset = self.position_jitter * self.jitter_sign
                self.jitter_sign *= -1
                snapshot['positions'] = [max(0, min(1000, position + offset))
                                         for position in snapshot['positions']]
            return snapshot

    def _write(self, name, values):
        with self.lock:
            self.events.append((name, list(values)))
            if not self.online:
                raise InspireHandError('serial_disconnected', dispatched=False)
            if name == 'angles':
                self.angle_written.set()
                if self.angle_error is not None:
                    raise self.angle_error
                self.data['angle_targets'] = list(values)
                if self.follows:
                    self.data['positions'] = list(values)
                    self.data['statuses'] = [self.motion_status] * 6
                else:
                    self.data['statuses'] = [1] * 6
            else:
                field = {'forces': 'force_limits', 'speeds': 'speed_settings'}[name]
                self.data[field] = list(values)
        if name == 'angles' and self.angle_callback is not None:
            self.angle_callback(self)
        return {'acknowledged': True, 'register': name, 'values': list(values)}

    def write_angles(self, values):
        return self._write('angles', values)

    def write_forces(self, values):
        return self._write('forces', values)

    def write_speeds(self, values):
        return self._write('speeds', values)

    def close(self):
        with self.lock:
            self.events.append(('close',))

    def writes(self, name=None):
        with self.lock:
            return [copy.deepcopy(event) for event in self.events
                    if event[0] in ('angles', 'forces', 'speeds')
                    and (name is None or event[0] == name)]


class InspireHandControllerTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='inspire_policy_')
        self.directory = Path(self.temporary.name)
        self.hands = {'left': FakeHand(), 'right': FakeHand()}
        self.opened = []
        self.controllers = []

    def tearDown(self):
        for controller in reversed(self.controllers):
            controller.close()
        self.temporary.cleanup()

    def factory(self, side, port, hand_id):
        self.opened.append((side, port, hand_id))
        self.hands[side].data['hand_id'] = hand_id
        return self.hands[side]

    def controller(self, **options):
        arguments = {'left_port': str(self.directory / 'left-port'),
                     'right_port': str(self.directory / 'right-port'),
                     'actuate': True,
                     'state_dir': str(self.directory / 'state'),
                     'protocol_factory': self.factory}
        arguments.update(options)
        controller = InspireHandController(**arguments)
        self.controllers.append(controller)
        return controller

    def move(self, controller, request_id='move', side='left', angles=None, duration_s=0.5):
        return controller.move(request_id=request_id, reason='test', side=side,
                               angles=[900] * 6 if angles is None else angles,
                               duration_s=duration_s)

    def test_startup_is_lazy_and_readonly_commands_never_write(self):
        controller = InspireHandController(
            left_port=str(self.directory / 'left-port'),
            right_port=str(self.directory / 'right-port'),
            state_dir=str(self.directory / 'state'), protocol_factory=self.factory)
        self.controllers.append(controller)
        self.assertEqual(self.opened, [], 'constructing a tool must not open a device')
        self.assertEqual(self.hands['left'].events, [])
        self.assertFalse(self.move(controller)['ok'])
        self.assertFalse(controller.stop(request_id='stop', reason='test')['ok'])
        self.assertEqual(self.opened, [], 'readonly refusals must happen before opening ports')
        controller.state(side='both')
        controller.query('missing')
        self.assertEqual(self.hands['left'].writes() + self.hands['right'].writes(), [])

    def test_two_aliases_of_one_serial_device_are_rejected(self):
        device = self.directory / 'serial-device'
        device.touch()
        alias = self.directory / 'serial-alias'
        alias.symlink_to(device)
        with self.assertRaises(ValueError):
            self.controller(left_port=str(device), right_port=str(alias))
        self.assertEqual(self.opened, [])

    def test_invalid_targets_are_rejected_before_opening_ports(self):
        controller = self.controller()
        invalid = ([900] * 5, [900] * 7, [-1] + [900] * 5,
                   [1001] + [900] * 5, [float('nan')] + [900] * 5,
                   [900.5] + [900] * 5, [True] + [900] * 5)
        for index, angles in enumerate(invalid):
            with self.subTest(angles=angles):
                result = self.move(controller, 'bad-' + str(index), angles=angles)
                self.assertFalse(result['ok'])
        self.assertEqual(self.opened, [])
        self.assertEqual(self.hands['left'].writes(), [])

    def test_move_rejects_both_hands_before_opening_ports(self):
        controller = self.controller()
        result = self.move(controller, side='both')
        self.assertFalse(result['ok'])
        self.assertEqual(self.opened, [])

    def test_more_than_200_from_measured_position_never_writes(self):
        controller = self.controller()
        result = self.move(controller, angles=[799] + [1000] * 5)
        self.assertFalse(result['ok'])
        self.assertTrue(self.opened, 'delta must be checked against a measured position')
        self.assertEqual(self.hands['left'].writes(), [])

    def test_invalid_measured_positions_never_become_motion_baselines(self):
        controller = self.controller()
        for index, positions in enumerate(([1000] * 5, [65535] + [1000] * 5,
                                            [-1] + [1000] * 5, [True] + [1000] * 5)):
            with self.subTest(positions=positions):
                self.hands['left'].data['positions'] = positions
                result = self.move(controller, request_id='bad-feedback-' + str(index))
                self.assertFalse(result['ok'])
                self.assertEqual(self.hands['left'].writes(), [])

    def test_unset_angle_targets_are_readable_and_do_not_replace_measured_positions(self):
        self.hands['left'].data['angle_targets'] = [-1] * 6
        controller = self.controller()
        state = controller.state(side='left')
        self.assertTrue(state['ok'], state)
        self.assertEqual(state['hands']['left']['angle_targets'], [-1] * 6)
        self.assertEqual(self.hands['left'].writes(), [])
        moved = self.move(controller)
        self.assertTrue(moved['reached'], moved)
        self.assertEqual(self.hands['left'].data['positions'], [900] * 6)

    def test_fault_temperature_and_stall_preflight_prevents_all_writes(self):
        controller = self.controller()
        for field, bad in (('errors', 1), ('temperatures_c', 60),
                           ('statuses', 5), ('statuses', 6), ('statuses', 7)):
            with self.subTest(field=field, value=bad):
                original = self.hands['right'].data[field][0]
                self.hands['right'].data[field][0] = bad
                result = self.move(controller, request_id=field + str(bad), side='right')
                self.assertFalse(result['ok'])
                self.assertEqual(self.hands['left'].writes() + self.hands['right'].writes(), [],
                                 'a failed preflight must not configure or actuate either hand')
                self.hands['right'].data[field][0] = original

    def test_stop_does_not_write_a_hardware_hold_in_a_protection_state(self):
        controller = self.controller()
        for field, bad in (('errors', 1), ('temperatures_c', 60), ('statuses', 5)):
            with self.subTest(field=field):
                original = self.hands['left'].data[field][0]
                self.hands['left'].data[field][0] = bad
                result = controller.stop(request_id='stop-' + field, reason='test', side='left')
                self.assertFalse(result['ok'])
                self.assertFalse(result['physical_hold_confirmed'])
                self.assertEqual(self.hands['left'].writes(), [],
                                 'a protective stop must not energize a measured-position hold')
                self.hands['left'].data[field][0] = original

    def test_undefined_status_is_preserved_but_blocks_move_and_stop_before_any_write(self):
        controller = self.controller()
        for side in ('left', 'right'):
            for status in (4, 255):
                with self.subTest(side=side, status=status):
                    hand = self.hands[side]
                    original = copy.deepcopy(hand.data)
                    # One unsupported axis must be sufficient; other axes being
                    # stopped cannot establish the state of this axis.
                    statuses = [2] * 6
                    statuses[3] = status
                    hand.data['statuses'] = statuses
                    before = hand.writes()
                    state = controller.state(side=side)
                    self.assertTrue(state['hands'][side]['available'], state)
                    self.assertEqual(state['hands'][side]['statuses'], statuses,
                                     'unknown status values must remain raw observations')
                    moved = self.move(controller, request_id='undefined-move-' + side + str(status),
                                      side=side)
                    self.assertFalse(moved['ok'], moved)
                    self.assertFalse(moved.get('dispatched'), moved)
                    self.assertFalse(moved.get('reached', False), moved)
                    self.assertEqual(hand.writes(), before,
                                     'unsupported feedback must block force, speed and angle writes')
                    stopped = controller.stop(request_id='undefined-stop-' + side + str(status),
                                              reason='test', side=side)
                    self.assertFalse(stopped['ok'], stopped)
                    self.assertFalse(stopped.get('dispatched'), stopped)
                    self.assertFalse(stopped['physical_hold_confirmed'], stopped)
                    self.assertEqual(hand.writes(), before,
                                     'unsupported feedback cannot justify energizing a hold')
                    observed = controller.state(side=side)
                    self.assertEqual(observed['hands'][side]['statuses'], statuses)
                    self.assertEqual(hand.data['force_limits'], original['force_limits'])
                    self.assertEqual(hand.data['speed_settings'], original['speed_settings'])
                    self.assertEqual(hand.data['positions'], original['positions'])
                    hand.data = original

    def test_ack_without_measured_motion_is_not_reached(self):
        self.hands['left'].follows = False
        controller = self.controller()
        result = self.move(controller)
        self.assertTrue(self.hands['left'].writes('angles'), 'the fake acknowledged angle commands')
        self.assertFalse(result['ok'])
        self.assertFalse(result['reached'])
        self.assertEqual(result['status'], 'not_reached')
        self.assertEqual(self.hands['left'].data['positions'], [1000] * 6)

    def test_position_match_with_moving_status_does_not_confirm_move_or_stop(self):
        self.hands['left'].motion_status = 1
        controller = self.controller()
        moved = self.move(controller)
        self.assertEqual(self.hands['left'].data['positions'], [900] * 6)
        self.assertFalse(moved['ok'])
        self.assertFalse(moved['reached'])
        writes = self.hands['left'].writes('angles')
        self.assertEqual(sum(values == [900] * 6 for _, values in writes), 1,
                         'waiting for stopped feedback must not resend the final move target')
        stopped = controller.stop(request_id='stop', reason='test', side='left')
        self.assertFalse(stopped['ok'])
        self.assertFalse(stopped['physical_hold_confirmed'])
        self.assertFalse(stopped['reached'])
        self.assertEqual(len(self.hands['left'].writes('angles')), len(writes) + 1,
                         'stop may write one hold target, with no retries during confirmation')

    def test_positions_inside_arrival_tolerance_still_require_stability(self):
        self.hands['left'].position_jitter = 10
        controller = self.controller()
        result = self.move(controller)
        self.assertEqual(self.hands['left'].data['statuses'], [2] * 6)
        self.assertTrue(all(abs(position - 900) <= 20 for position in result['positions']))
        self.assertFalse(result['ok'])
        self.assertFalse(result['reached'],
                         'alternating measurements 20 units apart are not a stable arrival')

    def test_measured_motion_confirms_reached_and_limits_never_increase(self):
        self.hands['left'].data['force_limits'] = [0, 20, 100, 101, 500, 1000]
        self.hands['left'].data['speed_settings'] = [5, 0, 40, 100, 101, 500]
        controller = self.controller()
        result = self.move(controller)
        self.assertTrue(result['ok'], result)
        self.assertTrue(result['reached'])
        self.assertEqual(self.hands['left'].data['positions'], [900] * 6)
        self.assertEqual(self.hands['left'].data['force_limits'], [0, 20, 100, 100, 100, 100])
        self.assertEqual(self.hands['left'].data['speed_settings'], [5, 0, 40, 100, 100, 100])
        with self.hands['left'].lock:
            events = list(self.hands['left'].events)
        self.assertGreater(max(index for index, event in enumerate(events) if event[0] == 'read'),
                           max(index for index, event in enumerate(events) if event[0] == 'angles'),
                           'completion must include a measurement after the last angle write')
        self.assertEqual(self.hands['right'].writes(), [])
        before = self.hands['left'].writes()
        controller.close()
        self.assertEqual(self.hands['left'].writes(), before,
                         'closing a tool must not send a new actuator command')

    def test_completed_request_is_not_replayed_in_memory_or_after_restart(self):
        controller = self.controller()
        first = self.move(controller)
        self.assertTrue(first['reached'], first)
        before = self.hands['left'].writes()
        replay = self.move(controller)
        self.assertTrue(replay['reached'], replay)
        self.assertEqual(self.hands['left'].writes(), before)
        controller.close()
        self.hands['left'] = FakeHand()
        restarted = self.controller()
        replay = self.move(restarted)
        self.assertTrue(replay['reached'], replay)
        self.assertEqual(self.hands['left'].writes(), [])

    def test_same_id_with_changed_angles_is_a_conflict(self):
        controller = self.controller()
        self.assertTrue(self.move(controller)['ok'])
        before = self.hands['left'].writes()
        conflict = self.move(controller, angles=[850] * 6)
        self.assertFalse(conflict['ok'])
        self.assertIn('conflict', conflict['error'])
        self.assertEqual(self.hands['left'].writes(), before)

    def test_receipt_history_binds_ports_and_hand_ids_on_restart(self):
        self.hands['left'].angle_error = InspireHandError(
            'serial_timeout', dispatched=True, outcome_unknown=True)
        controller = self.controller()
        self.assertTrue(self.move(controller)['outcome_unknown'])
        controller.close()
        before = list(self.opened)
        for changes in ({'left_port': str(self.directory / 'other-left-port')}, {'left_id': 2}):
            with self.subTest(changes=changes):
                with self.assertRaises(ValueError):
                    self.controller(**changes)
        self.assertEqual(self.opened, before, 'changed hardware must be rejected before opening it')

    def test_state_only_history_allows_port_mapping_to_be_completed(self):
        controller = self.controller(right_port=None, actuate=False)
        self.assertTrue(controller.state(side='left')['ok'])
        self.assertEqual(self.hands['left'].writes(), [])
        controller.close()
        changed = self.controller(left_port=str(self.directory / 'other-left-port'), right_id=2,
                                  actuate=False)
        self.assertTrue(changed.state(side='both')['ok'])
        self.assertEqual(self.hands['left'].writes() + self.hands['right'].writes(), [])

    def test_write_timeout_is_unknown_and_is_never_automatically_retried(self):
        self.hands['left'].angle_error = InspireHandError(
            'serial_timeout', dispatched=True, outcome_unknown=True)
        controller = self.controller()
        first = self.move(controller)
        self.assertFalse(first['ok'])
        self.assertTrue(first['outcome_unknown'])
        self.assertEqual(len(self.hands['left'].writes('angles')), 1)
        before = self.hands['left'].writes()
        replay = self.move(controller)
        self.assertTrue(replay['outcome_unknown'])
        self.assertEqual(self.hands['left'].writes(), before)
        unresolved = self.move(controller, request_id='new-id', angles=[850] * 6)
        self.assertFalse(unresolved['ok'])
        self.assertEqual(self.hands['left'].writes(), before,
                         'a new ID must not bypass an unresolved motion')
        controller.close()
        self.hands['left'] = FakeHand()
        restarted = self.controller()
        replay = self.move(restarted)
        self.assertTrue(replay['outcome_unknown'])
        self.assertEqual(self.hands['left'].writes(), [])

    def test_unknown_stop_does_not_resolve_an_earlier_unknown_move(self):
        self.hands['left'].angle_error = InspireHandError(
            'serial_timeout', dispatched=True, outcome_unknown=True)
        controller = self.controller()
        self.assertTrue(self.move(controller)['outcome_unknown'])
        stopped = controller.stop(request_id='stop', reason='test', side='left')
        self.assertFalse(stopped['ok'])
        self.assertTrue(stopped['outcome_unknown'])
        self.assertFalse(stopped['physical_hold_confirmed'])
        self.assertTrue(controller.query('move')['outcome_unknown'])
        self.hands['left'].angle_error = None
        before = self.hands['left'].writes()
        blocked = self.move(controller, request_id='new-move')
        self.assertFalse(blocked['ok'])
        self.assertEqual(self.hands['left'].writes(), before,
                         'an unconfirmed stop must not clear the unknown-motion barrier')

    def test_stop_from_another_thread_cancels_interpolation_then_holds_once(self):
        controller = self.controller()
        outcomes = []
        failures = []

        def run_move():
            try:
                outcomes.append(self.move(controller, duration_s=2.0))
            except BaseException as error:
                failures.append(error)

        thread = threading.Thread(target=run_move)
        thread.start()
        try:
            self.assertTrue(self.hands['left'].angle_written.wait(2), 'move never began')
            stopped = controller.stop(request_id='stop', reason='test', side='left')
            thread.join(2)
            self.assertFalse(thread.is_alive(), 'stop waited for the whole trajectory')
            self.assertEqual(failures, [])
            self.assertTrue(stopped['ok'], stopped)
            self.assertTrue(outcomes)
            self.assertFalse(outcomes[0].get('reached', False))
            self.assertNotEqual(outcomes[0]['status'], 'finished')
            writes = self.hands['left'].writes('angles')
            self.assertEqual(writes[-1][1], self.hands['left'].data['positions'])
            self.assertNotEqual(writes[-1][1], [900] * 6, 'stop arrived after the target')
            time.sleep(0.15)
            self.assertEqual(self.hands['left'].writes('angles'), writes,
                             'no trajectory writes may follow the stop hold')
        finally:
            if thread.is_alive():
                controller.stop(request_id='cleanup', reason='cleanup', side='left')
                thread.join(3)

    def test_disconnect_and_reconnect_never_resume_old_motion(self):
        controller = self.controller()

        def disconnect(hand):
            hand.online = False

        self.hands['left'].angle_callback = disconnect
        first = self.move(controller)
        self.assertFalse(first['ok'])
        before = self.hands['left'].writes()
        self.hands['left'].online = True
        self.hands['left'].angle_callback = None
        controller.state(side='left')
        controller.query('move')
        self.move(controller)
        self.assertEqual(self.hands['left'].writes(), before,
                         'reconnection and replay must not restart interrupted interpolation')

    def test_close_waits_for_inflight_move_without_closing_its_journal_early(self):
        controller = self.controller()
        in_flight = threading.Event()
        release_ack = threading.Event()
        closed = threading.Event()
        outcomes, failures = [], []

        def pause_ack(hand):
            in_flight.set()
            if not release_ack.wait(3):
                raise RuntimeError('test did not release the in-flight acknowledgement')

        def move_in_thread():
            try:
                outcomes.append(self.move(controller, duration_s=2.0))
            except BaseException as error:
                failures.append(error)

        def close_in_thread():
            try:
                controller.close()
            except BaseException as error:
                failures.append(error)
            finally:
                closed.set()

        self.hands['left'].angle_callback = pause_ack
        mover = threading.Thread(target=move_in_thread)
        closer = threading.Thread(target=close_in_thread)
        mover.start()
        try:
            self.assertTrue(in_flight.wait(2), 'move did not reach an in-flight serial write')
            before = self.hands['left'].writes('angles')
            closer.start()
            self.assertFalse(closed.wait(0.05), 'close must wait for the active transaction')
            release_ack.set()
            mover.join(2)
            closer.join(2)
            self.assertFalse(mover.is_alive() or closer.is_alive())
            self.assertEqual(failures, [], 'shutdown must leave the journal open until move saves its receipt')
            self.assertTrue(outcomes)
            self.assertFalse(outcomes[0].get('reached', False))
            self.assertEqual(self.hands['left'].writes('angles'), before,
                             'shutdown must not send another trajectory or hold command')
        finally:
            release_ack.set()
            mover.join(3)
            if closer.ident is not None:
                closer.join(3)


if __name__ == '__main__':
    unittest.main()
