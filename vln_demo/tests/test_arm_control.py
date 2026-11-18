"""The bridge's arm outlet client against the outlet's real core (simulated robot, no DDS)."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import threading
import time
import unittest

from agent_harness import ros_sensor_bridge as bridge
from agent_harness.arm_control import ARM_OPS, ARM_WRITES, ArmOutletClient
from agent_harness.arm_kinematics import MODEL_PATH

WORKSPACE = Path(__file__).resolve().parents[2]


def simulator_binary():
    """The DDS-free arm outlet built with navigation_bridge, or None when it is not built.

    G1_ARM_OUTLET_SIM names another build, for running these tests before the
    workspace build has been updated.
    """
    candidates = [os.getenv('G1_ARM_OUTLET_SIM', ''),
                  str(WORKSPACE / 'lidar_navigation/build/navigation_bridge/g1_arm_outlet_sim')]
    for path in candidates:
        if path and os.access(path, os.X_OK):
            return path
    return None


class Simulator:
    """One simulated arm outlet on a private socket; simulated time runs `scale` times real time."""

    def __init__(self, scale=10, end_effector='rubber_hand'):
        self.temporary = tempfile.TemporaryDirectory(prefix='arm_sim_')
        self.path = str(Path(self.temporary.name) / 'arm.sock')
        self.process = subprocess.Popen(
            [simulator_binary(), '--socket', self.path, '--model', str(MODEL_PATH),
             '--end-effector', end_effector, '--time-scale', str(scale)],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        if self.process.stdout.readline().strip() != 'ready':
            raise RuntimeError('arm outlet simulator did not start: ' + self.process.stderr.read())
        self.client = ArmOutletClient(self.path)

    def sim(self, **changes):
        return self.client.call(dict(changes, op='sim'))

    def state(self):
        return self.client.request({'op': 'arm_state'})['arm']

    def wait(self, condition, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            arm = self.state()
            if condition(arm):
                return arm
            time.sleep(0.01)
        raise AssertionError('arm outlet condition timed out: ' + json.dumps(self.state())[:600])

    def close(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=3)
        self.process.stdout.close()
        self.process.stderr.close()
        self.temporary.cleanup()


def elbow_move(arm, request_id, delta, seconds, steps=4, owner='alice'):
    """Both elbows (joints 6 and 13 of 17) by `delta` from the commanded pose."""
    start = arm['q_cmd'][3:]
    points = []
    for step in range(1, steps + 1):
        point = list(start)
        point[3] += delta * step / steps
        point[10] += delta * step / steps
        points.append(point)
    return {'op': 'arm_move', 'owner': owner, 'id': request_id, 'reason': 'test', 'start': start,
            'points': points, 'dt': [seconds / steps] * steps}


class ArmOutletClientWithoutOutletTests(unittest.TestCase):
    def test_no_outlet_means_nothing_was_sent(self):
        with tempfile.TemporaryDirectory() as directory:
            client = ArmOutletClient(str(Path(directory) / 'absent.sock'))
            for op in ('arm_state', 'arm_engage', 'arm_move', 'arm_cancel', 'arm_release', 'arm_query'):
                with self.subTest(op=op):
                    reply = client.request({'op': op, 'owner': 'alice'})
                    self.assertEqual(reply['error'], 'arm_outlet_unavailable')
                    self.assertFalse(reply['dispatched'])
                    self.assertNotIn('outcome_unknown', reply)
            self.assertEqual(client.summary(), {'available': False, 'reason': 'arm_outlet_unavailable'})
            self.assertEqual(client.request({'op': 'arm_dance'})['error'], 'unknown_arm_operation')

    def test_a_silent_outlet_is_an_unknown_outcome_and_stale_replies_are_ignored(self):
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory) / 'silent.sock')
            server = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            server.bind(path)
            try:
                client = ArmOutletClient(path, timeout_s=0.15)
                started = time.monotonic()
                reply = client.request({'op': 'arm_move', 'owner': 'alice', 'id': 'x'})
                self.assertEqual(reply['error'], 'arm_outlet_timeout')
                self.assertTrue(reply['outcome_unknown'])
                self.assertLess(time.monotonic() - started, 1.0)
                sent = json.loads(server.recv(65536).decode())
                self.assertEqual((sent['v'], sent['op'], sent['owner'], sent['id']), (1, 'move', 'alice', 'x'))

                def answer_late_then_right():
                    data, peer = server.recvfrom(65536)
                    request = json.loads(data.decode())
                    server.sendto(json.dumps({'v': 1, 'seq': request['seq'] - 1, 'ok': True, 'stale': True}).encode(), peer)
                    server.sendto(b'not json', peer)
                thread = threading.Thread(target=answer_late_then_right)
                thread.start()
                reply = ArmOutletClient(path, timeout_s=0.3).request({'op': 'arm_state'})
                thread.join()
                self.assertNotIn('stale', reply)
                self.assertTrue(reply.get('outcome_unknown'))
            finally:
                server.close()

    def test_oversized_request_is_refused_before_sending(self):
        client = ArmOutletClient('/nonexistent/arm.sock')
        reply = client.request({'op': 'arm_move', 'owner': 'a', 'id': 'big', 'points': [[0.123456789] * 14] * 800})
        self.assertEqual(reply['error'], 'arm_request_too_large')
        self.assertFalse(reply['dispatched'])

    def test_bridge_routes_arm_operations_off_the_serial_ros_lane(self):
        # A live step query renews the motion heartbeat and must obey the write gate.
        self.assertEqual(ARM_WRITES, {'arm_engage', 'arm_move', 'arm_cancel', 'arm_release',
                                     'arm_step', 'arm_step_query', 'arm_step_cancel'})
        self.assertEqual(ARM_OPS, ARM_WRITES | {'arm_state', 'arm_query'})
        for op in ARM_OPS:
            # Not queued behind lidar or camera service calls: a stop is never late.
            self.assertTrue(bridge.is_cache_read(json.dumps({'op': op})), op)
        self.assertTrue(ARM_WRITES <= bridge.MOTION_WRITES)
        self.assertFalse(bridge.is_cache_read(json.dumps({'op': 'manual_step'})))

        class Node:
            pass
        node = Node()
        reply = bridge.dispatch_request(json.dumps({'op': 'arm_state'}), node, None, None, None)
        self.assertEqual((reply['error'], reply['dispatched']), ('arm_outlet_unavailable', False))
        with tempfile.TemporaryDirectory() as directory:
            node.arm = ArmOutletClient(str(Path(directory) / 'absent.sock'))
            reply = bridge.dispatch_request(json.dumps({'op': 'arm_engage', 'owner': 'a'}), node, None, None, None)
            self.assertEqual(reply['error'], 'arm_outlet_unavailable')


@unittest.skipUnless(simulator_binary(), 'needs g1_arm_outlet_sim built with navigation_bridge')
class ArmOutletClientTests(unittest.TestCase):
    def setUp(self):
        self.sim = Simulator()
        self.addCleanup(self.sim.close)
        self.client = self.sim.client

    def engage(self):
        reply = self.client.request({'op': 'arm_engage', 'owner': 'alice'})
        self.assertTrue(reply['accepted'], reply)
        return self.sim.wait(lambda arm: arm['state'] == 'holding')

    def test_state_before_anything_is_taken(self):
        arm = self.sim.state()
        self.assertEqual((arm['state'], arm['engaged'], arm['weight'], arm['hold']), ('released', False, 0.0, 'none'))
        self.assertEqual(arm['end_effector'], 'rubber_hand')
        self.assertEqual(len(arm['q']), 17)
        self.assertNotIn('q_cmd', arm)
        self.assertTrue(arm['controller']['walking'])
        self.assertEqual(self.client.summary()['state'], 'released')
        reply = self.client.request({'op': 'arm_state'})
        self.assertFalse({'v', 'seq', 'op'} & set(reply), 'transport fields leak into the bridge reply')

    def test_engage_move_query_and_release_through_the_real_core(self):
        arm = self.engage()
        self.assertEqual(arm['weight'], 1.0)
        self.assertEqual(arm['q_cmd'], arm['q'])
        accepted = self.client.request(elbow_move(arm, 'm1', 0.4, 1.0))
        self.assertTrue(accepted['accepted'], accepted)
        self.assertEqual((accepted['status'], accepted['arm']['state']), ('executing', 'moving'))
        running = self.client.request({'op': 'arm_query', 'id': 'm1'})
        self.assertTrue(running['found'])
        done = self.sim.wait(lambda value: value['state'] == 'holding')
        self.assertAlmostEqual(done['q_cmd'][6], arm['q_cmd'][6] + 0.4, places=5)
        self.assertAlmostEqual(done['q'][13], arm['q'][13] + 0.4, places=5)
        receipt = self.client.request({'op': 'arm_query', 'id': 'm1'})
        self.assertEqual((receipt['status'], receipt['reason'], receipt['ok']), ('finished', 'arrived', True))
        self.assertEqual(done['trajectory']['id'], 'm1')
        self.assertFalse(done['trajectory']['active'])
        released = self.client.request({'op': 'arm_release', 'owner': 'alice', 'reason': 'done'})
        self.assertTrue(released['accepted'])
        final = self.sim.wait(lambda value: value['state'] == 'released')
        self.assertEqual((final['weight'], final['engaged']), (0.0, False))

    def test_finished_receipt_keeps_its_measured_pose_after_another_move(self):
        arm = self.engage()
        self.sim.sim(follow=False)
        self.assertTrue(self.client.request(elbow_move(arm, 'first', 0.03, 1.0))['accepted'])
        held = self.sim.wait(lambda value: value['state'] == 'holding')
        self.assertNotEqual(held['q_cmd'], arm['q'])
        first = self.client.request({'op': 'arm_query', 'id': 'first'})
        self.assertEqual(first['status'], 'finished')
        self.assertEqual(first['final_q'], arm['q'])
        self.sim.sim(follow=True)
        self.assertTrue(self.client.request(elbow_move(held, 'next', 0.1, 1.0))['accepted'])
        after = self.sim.wait(lambda value: value['state'] == 'holding')
        self.assertNotEqual(after['q'], first['final_q'])
        self.assertEqual(self.client.request({'op': 'arm_query', 'id': 'first'})['final_q'], first['final_q'])

    def test_the_outlet_refuses_what_the_planner_must_not_send(self):
        arm = self.engage()
        fast = self.client.request(elbow_move(arm, 'fast', 1.0, 0.5))
        self.assertEqual((fast['error'], fast['joint'], fast['accepted']), ('joint_speed', 'left_elbow', False))
        stale = elbow_move(arm, 'stale', 0.2, 1.0)
        stale['start'][0] += 0.3
        self.assertEqual(self.client.request(stale)['error'], 'start_mismatch')
        self.assertEqual(self.sim.state()['state'], 'holding')

    def test_cancel_stops_and_holds_and_is_not_delayed_by_other_requests(self):
        arm = self.engage()
        self.assertTrue(self.client.request(elbow_move(arm, 'c', 0.7, 2.0))['accepted'])
        self.sim.wait(lambda value: value['q_cmd'][6] > arm['q_cmd'][6] + 0.1)
        started = time.monotonic()
        cancelled = self.client.request({'op': 'arm_cancel', 'owner': 'alice', 'id': '', 'reason': 'robot_stop'})
        self.assertLess(time.monotonic() - started, 0.3)
        self.assertTrue(cancelled['cancelled'])
        held = self.sim.wait(lambda value: value['state'] == 'holding')
        self.assertLess(held['q_cmd'][6], arm['q_cmd'][6] + 0.65, 'the move ran on after the cancel')
        self.assertEqual(held['weight'], 1.0)
        receipt = self.client.request({'op': 'arm_query', 'id': 'c'})
        self.assertEqual((receipt['status'], receipt['reason']), ('cancelled', 'robot_stop'))

    def test_handheld_holds_and_a_non_walking_controller_releases(self):
        arm = self.engage()
        self.assertTrue(self.client.request(elbow_move(arm, 'h', 0.7, 2.0))['accepted'])
        self.sim.wait(lambda value: value['q_cmd'][6] > arm['q_cmd'][6] + 0.1)
        self.sim.sim(takeover=True)
        held = self.sim.wait(lambda value: value['state'] == 'holding')
        self.assertEqual((held['hold'], held['weight']), ('manual_takeover', 1.0))
        self.assertEqual(self.client.request({'op': 'arm_query', 'id': 'h'})['reason'], 'manual_takeover')
        refused = self.client.request(elbow_move(held, 'during', 0.1, 1.0))
        self.assertEqual(refused['error'], 'manual_takeover')
        self.sim.sim(takeover=False, walking=False)
        released = self.sim.wait(lambda value: value['state'] == 'released')
        self.assertEqual(released['fault'], 'controller_not_ready')
        self.assertFalse(released['controller']['walking'])
        self.assertEqual(self.client.request({'op': 'arm_engage', 'owner': 'alice'})['error'], 'controller_not_ready')

    def test_end_effector_is_reported_by_the_outlet(self):
        other = Simulator(end_effector='dex3')
        self.addCleanup(other.close)
        self.assertEqual(other.state()['end_effector'], 'dex3')


if __name__ == '__main__':
    unittest.main()
