"""ROS adapter + fake Unix receiver; no SDK, sensors, or actuator publisher.

After building: RUN_ROS_BRIDGE_SIM_TESTS=1 ROS_DOMAIN_ID=230
ROS_LOCALHOST_ONLY=1 python3 test_navigation_bridge_ros.py -v.
"""
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import tempfile
import threading
import time
import unittest

try:
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from plan_interfaces.msg import CmdVelOri, NavigationControl, ManualSegment
    from plan_interfaces.srv import CancelNavigationGoal, ManualStep as ManualStepService
    ROS_READY = True
except ImportError:
    ROS_READY = False

PACKET = struct.Struct('<IHHIIQffffHHI')
STATUS = struct.Struct('<IHHQQQIIqqBBHhh')
IPC_VERSION = 4


@unittest.skipUnless(ROS_READY and os.getenv('RUN_ROS_BRIDGE_SIM_TESTS') == '1',
                     'requires built overlay and explicit isolated-test opt-in')
class BridgeSimulation(unittest.TestCase):
    def setUp(self):
        self.assertEqual(os.getenv('ROS_DOMAIN_ID'), '230')
        self.assertEqual(os.getenv('ROS_LOCALHOST_ONLY'), '1')
        self.child = self.node = self.receiver = self.worker = self.log = self.temporary = None
        self.initialized = self.running = False
        self.addCleanup(self.cleanup)
        self.temporary = tempfile.TemporaryDirectory(prefix='bridge_sim_')
        self.path = str(Path(self.temporary.name) / 'receiver.sock')
        self.receiver = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.receiver.bind(self.path)
        self.receiver.settimeout(.02)
        self.packets, self.states = [], []
        self.reply_to_resume = False
        # None: the fake SDK never answers status queries; otherwise these flags.
        self.status_flags = None
        # (sink, controller_state, fsm_id, fsm_mode) the fake SDK reports with each status.
        self.status_output = (1, 5, 0, 0)
        self.peer = None
        self.running = True
        self.worker = threading.Thread(target=self.receive, daemon=True)
        self.worker.start()
        rclpy.init()
        self.initialized = True
        self.node = rclpy.create_node('bridge_simulated_input')
        self.command_pub = self.node.create_publisher(CmdVelOri, '/g1/cmd_vel_ori', qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.control_pub = self.node.create_publisher(NavigationControl, '/g1/navigation/control', latched)
        self.step_client = self.node.create_client(ManualStepService, '/g1/control/manual_step')
        self.cancel_client = self.node.create_client(CancelNavigationGoal, '/g1/control/cancel')
        self.pause_client = self.node.create_client(Trigger, '/g1/control/pause')
        self.node.create_subscription(String, '/g1/navigation/bridge_state',
                                      lambda value: self.states.append(json.loads(value.data)), 10)
        self.resume_client = self.node.create_client(Trigger, '/g1/navigation/bridge_resume')
        self.child = None
        self.log = tempfile.TemporaryFile(mode='w+')
        self.start_adapter()
        self.until(lambda: self.command_pub.get_subscription_count() > 0 and self.peer is not None)
        # Our writer can see the adapter's reader before the adapter has matched
        # us; a best-effort first command would then be lost.
        self.spin(.5)

    def receive(self):
        while self.running:
            try:
                data, peer = self.receiver.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(data) == PACKET.size:
                fields = PACKET.unpack(data)
                self.peer = peer
                self.packets.append(dict(version=fields[1], kind=fields[2], size=fields[3],
                                         sequence=fields[5], lx=fields[6], ly=fields[7], rx=fields[8]))
                if fields[2] == 2 and self.status_flags is not None:
                    sink, state, fsm_id, fsm_mode = self.status_output
                    reason = 4 if self.status_flags & 128 else 0
                    self.receiver.sendto(STATUS.pack(0x47314E42, IPC_VERSION, STATUS.size, 111, 222, fields[5],
                                                     self.status_flags, reason, 0, 1, sink, state, 0,
                                                     fsm_id, fsm_mode), peer)
                if fields[2] == 3 and self.reply_to_resume:
                    # Resume acknowledgment has no Fusion flag or matching epoch.
                    self.receiver.sendto(STATUS.pack(0x47314E42, IPC_VERSION, STATUS.size, 111, 222,
                                                     fields[5], 16 | 32, 0, 0, 1, 1, 0, 0, 0, 0), peer)

    def start_adapter(self, parameters='navigation_bridge.yaml'):
        binary = Path(get_package_prefix('navigation_bridge')) / 'lib/navigation_bridge/navigation_bridge_node'
        config = Path(get_package_share_directory('navigation_bridge')) / 'config' / parameters
        self.child = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config), '-p', 'fusion_mode:=true',
                                       '-p', 'ipc.socket_path:=' + self.path],
                                      stdout=self.log, stderr=subprocess.STDOUT)

    def stop_adapter(self):
        if self.child is not None:
            if self.child.poll() is None:
                self.child.send_signal(signal.SIGINT)
            try:
                self.child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait(timeout=3)
            self.child = None

    def cleanup(self):
        self.stop_adapter()
        if self.node is not None:
            self.node.destroy_node()
        if self.initialized:
            rclpy.shutdown()
        self.running = False
        if self.receiver is not None:
            self.receiver.close()
        if self.worker is not None:
            self.worker.join(timeout=1)
        if self.log is not None:
            self.log.close()
        if self.temporary is not None:
            self.temporary.cleanup()

    def until(self, condition, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            if self.child is not None and self.child.poll() is not None:
                self.log.seek(0)
                self.fail('ROS adapter exited: ' + self.log.read())
            rclpy.spin_once(self.node, timeout_sec=.01)
        self.log.seek(0)
        self.fail('isolated adapter condition timed out: ' + self.log.read())

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.01)

    def commands(self):
        return [packet for packet in self.packets if packet['kind'] == 1]

    def send_command(self, age=0., vx=.5):
        value = CmdVelOri()
        now = self.node.get_clock().now().nanoseconds - int(age * 1e9)
        value.header.stamp.sec, value.header.stamp.nanosec = divmod(now, 1000000000)
        # Metadata deliberately does not match any manager or SDK session.
        value.fusion_valid = False
        value.map_session_id = 'unrelated-session'
        value.control_epoch, value.generation = 999, 999
        value.v_x, value.v_y, value.v_yaw, value.ori_yaw = vx, 0., .1, 0.
        self.command_pub.publish(value)

    def send_control(self, enabled, discard=False, generation=3, replacement_goal_id='replacement-a'):
        value = NavigationControl()
        value.header.stamp.sec = 1  # No control-message freshness/identity permit.
        value.map_session_id = 'different-control-session'
        value.control_epoch, value.generation = 123, generation
        value.enabled, value.discard_previous_path = enabled, discard
        value.replacement_goal_id = replacement_goal_id
        self.control_pub.publish(value)

    def test_no_sdk_status_or_manager_lease_but_explicit_pause_and_original_validation_remain(self):
        self.send_command()
        self.until(lambda: len(self.commands()) == 1)
        first = self.commands()[0]
        self.assertEqual((first['version'], first['size']), (IPC_VERSION, 48))
        self.assertAlmostEqual(first['ly'], .575, places=5)
        # The fake SDK never answers queries, and no manager control has been sent.
        self.spin(.65)
        self.send_command()
        self.until(lambda: len(self.commands()) == 2)
        self.assertGreater(self.commands()[-1]['sequence'], first['sequence'])

        pause_count = sum(packet['kind'] == 4 for packet in self.packets)
        self.send_control(False)
        self.until(lambda: sum(packet['kind'] == 4 for packet in self.packets) > pause_count)
        count = len(self.commands())
        self.send_command()
        self.spin(.15)
        self.assertEqual(len(self.commands()), count, 'explicit pause no longer blocks forwarding')
        self.send_control(True)
        self.until(lambda: any(packet['kind'] == 5 for packet in self.packets))
        self.send_command()
        self.until(lambda: len(self.commands()) == count + 1)

        pause_count = sum(packet['kind'] == 4 for packet in self.packets)
        self.send_control(False)
        self.until(lambda: sum(packet['kind'] == 4 for packet in self.packets) > pause_count)
        self.reply_to_resume = True
        self.assertTrue(self.resume_client.wait_for_service(timeout_sec=2))
        future = self.resume_client.call_async(Trigger.Request())
        self.until(future.done)
        self.assertTrue(future.result().success, future.result().message)
        count = len(self.commands())
        self.send_command()
        self.until(lambda: len(self.commands()) == count + 1)

        # An old, not-ready SDK diagnostic with a different mode does not permit
        # or deny normal forwarding. It has no authority over velocity output.
        self.receiver.sendto(STATUS.pack(0x47314E42, IPC_VERSION, STATUS.size, 1, 2, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0),
                             self.peer)
        self.until(lambda: self.states and self.states[-1].get('sdk_status_seen') and not self.states[-1]['ready'])
        self.assertFalse(self.states[-1]['ready'])
        count = len(self.commands())
        self.send_command()
        self.until(lambda: len(self.commands()) == count + 1)

        count = len(self.commands())
        self.send_command(age=.3)
        self.send_command(age=-.1)
        self.send_command(vx=float('nan'))
        self.spin(.15)
        self.assertEqual(len(self.commands()), count, 'original timestamp/finite checks were removed')

        self.send_control(True, discard=True, generation=10)
        self.until(lambda: any(packet['kind'] == 6 for packet in self.packets))
        clear_count = sum(packet['kind'] == 6 for packet in self.packets)
        self.send_control(True, discard=True, generation=10)
        self.spin(.12)
        self.assertEqual(sum(packet['kind'] == 6 for packet in self.packets), clear_count)
        self.send_control(True, discard=True, generation=1)
        self.spin(.12)
        self.assertEqual(sum(packet['kind'] == 6 for packet in self.packets), clear_count,
                         'diagnostic generation changes repeated an already applied Clear')
        self.send_control(True, discard=True, generation=1, replacement_goal_id='replacement-b')
        self.until(lambda: sum(packet['kind'] == 6 for packet in self.packets) == clear_count + 1)
        self.send_command()
        self.until(lambda: len(self.commands()) == count + 1)

    def call(self, client, request):
        self.until(client.service_is_ready)
        future = client.call_async(request)
        self.until(future.done)
        return future.result()

    def send_step(self, request_id='step-1', ly=.4, duration=.3, segments=None, owner='alice'):
        request = ManualStepService.Request()
        request.owner_id, request.request_id, request.reason = owner, request_id, 'test'
        for lx, step_ly, rx, seconds in segments or [(0., ly, .1, duration)]:
            segment = ManualSegment()
            segment.lx, segment.ly, segment.rx, segment.duration_s = lx, step_ly, rx, seconds
            request.segments.append(segment)
        response = self.call(self.step_client, request)
        return response.accepted, json.loads(response.result_json)

    def cancel_step(self, owner='alice', goal_id=''):
        request = CancelNavigationGoal.Request()
        request.owner_id, request.goal_id, request.reason = owner, goal_id, 'stop'
        response = self.call(self.cancel_client, request)
        return response.cancelled, json.loads(response.result_json)

    def manual_step(self):
        return (self.states[-1].get('manual_step') if self.states else None) or {}

    def sdk_ready(self, flags=16 | 1):
        self.status_flags = flags
        self.until(lambda: self.states and self.states[-1].get('ready') is (bool(flags & 16)) and
                   self.states[-1].get('manual_latched') is bool(flags & 2) and
                   self.states[-1].get('sdk_status_seen'))

    def test_manual_step_needs_a_live_sdk_and_is_refused_without_output(self):
        count = len(self.commands())
        accepted, body = self.send_step('blind')
        self.assertFalse(accepted)
        self.assertEqual(body['error'], 'sdk_bridge_unavailable')
        self.sdk_ready(flags=1)
        accepted, body = self.send_step('not-ready')
        self.assertEqual(body['error'], 'sdk_not_ready')
        self.sdk_ready(flags=16 | 1 | 2)
        accepted, body = self.send_step('held')
        self.assertEqual(body['error'], 'manual_takeover')
        self.spin(.1)
        self.assertEqual(len(self.commands()), count, 'a refused direct move produced output')

    def test_output_sink_and_a_controller_hold_are_reported_and_stop_direct_moves(self):
        self.sdk_ready()
        self.assertEqual(self.states[-1]['sink'], 'stick')
        self.assertEqual(self.states[-1]['controller_state'], 'unobserved')
        self.assertFalse(self.states[-1]['controller_holding'])
        # Official locomotion output, controller walking.
        self.status_output = (2, 1, 500, 0)
        self.until(lambda: self.states[-1].get('sink') == 'loco' and self.states[-1].get('fsm_id') == 500)
        self.assertEqual(self.states[-1]['controller_state'], 'walking')
        self.assertFalse(self.states[-1]['sdk_paused'])
        accepted, body = self.send_step('walk', duration=2.)
        self.assertTrue(accepted, body)
        self.until(lambda: self.manual_step().get('active'))
        # The controller leaves its walking state: the step stops and the outlet
        # reports a hold, which the queue treats like a pause.
        self.status_output = (2, 2, 1, 0)
        self.status_flags = 1 | 128
        self.until(lambda: self.states[-1].get('controller_holding') and not self.manual_step().get('active'))
        self.assertEqual(self.manual_step()['reason'], 'controller_not_ready')
        self.assertEqual(self.manual_step()['status'], 'interrupted')
        self.assertTrue(self.states[-1]['sdk_paused'])
        self.assertEqual(self.states[-1]['reason'], 'controller_not_ready')
        self.assertEqual(self.states[-1]['fsm_id'], 1)
        self.assertEqual(self.states[-1]['controller_state'], 'not_walking')
        accepted, body = self.send_step('refused')
        self.assertFalse(accepted)
        self.assertEqual(body['error'], 'controller_not_ready')

    def test_reserved_regular_arm_capability_follows_operating_submode(self):
        holding, reserved, inhibited = 128, 256, 512
        permission = 1 | holding | reserved | inhibited
        for fsm, mode, flags, available in (
                (501, 0, permission, True), (501, 1, permission, True),
                (501, 1, permission & ~reserved, False), (501, 1, permission & ~inhibited, False),
                (501, 1, permission | 16, False), (501, 1, permission | 64, False),
                (501, 2, permission, False), (802, 0, permission, False),
                (802, 1, permission, False)):
            with self.subTest(fsm=fsm, mode=mode, flags=flags):
                self.status_output = (2, 1, fsm, mode)
                self.status_flags = flags
                self.until(lambda: self.states and self.states[-1].get('fsm_id') == fsm and
                           self.states[-1].get('fsm_mode') == mode and
                           self.states[-1]['arm_regular_reserved'] is bool(flags & reserved) and
                           self.states[-1]['arm_velocity_inhibited'] is bool(flags & inhibited) and
                           self.states[-1]['ready'] is bool(flags & 16) and
                           self.states[-1]['sdk_explicitly_paused'] is bool(flags & 64))
                self.assertIs(self.states[-1]['outlet_arm_sdk_available'], available)

    def test_official_walk_run_routes_tracker_and_direct_velocity(self):
        self.stop_adapter()
        self.status_output = (2, 1, 802, 0)
        self.status_flags = 16 | 1
        self.start_adapter('navigation_bridge_official.yaml')
        self.until(lambda: self.states and self.states[-1].get('fsm_id') == 802
                   and self.states[-1].get('ready') and self.command_pub.get_subscription_count() > 0)
        self.spin(.3)

        count = len(self.commands())
        self.send_command(vx=.3)
        self.until(lambda: len(self.commands()) > count)
        self.assertAlmostEqual(self.commands()[-1]['ly'], .5)
        self.assertFalse(self.states[-1]['outlet_arm_sdk_available'])

        count = len(self.commands())
        accepted, body = self.send_step('walk-run-direct', ly=.25, duration=2.)
        self.assertTrue(accepted, body)
        self.until(lambda: any(abs(command['ly'] - .25) < 1e-6 for command in self.commands()[count:]))

        self.status_flags = 1 | 128 | 512
        self.until(lambda: self.states[-1]['arm_velocity_inhibited'] and not self.manual_step().get('active'))
        self.assertFalse(self.states[-1]['ready'])
        self.assertEqual(self.manual_step()['status'], 'interrupted')
        accepted, body = self.send_step('reserved-walk-run')
        self.assertFalse(accepted, body)

    def test_manual_step_preempts_tracker_output_then_releases_and_reports(self):
        self.sdk_ready()
        self.send_command()
        self.until(lambda: len(self.commands()) == 1)
        count = len(self.commands())
        accepted, body = self.send_step('step-1', ly=.4, duration=.3)
        self.assertTrue(accepted, body)
        self.assertEqual(body['status'], 'executing')
        self.until(lambda: len(self.commands()) > count and abs(self.commands()[-1]['ly'] - .4) < 1e-6)
        self.until(lambda: self.manual_step().get('active') and self.manual_step()['request_id'] == 'step-1')
        self.send_command(vx=.9)
        self.spin(.1)
        self.assertTrue(all(abs(packet['ly'] - .4) < 1e-6 for packet in self.commands()[count:]),
                        'tracker command leaked through during the manual step')
        self.until(lambda: not self.manual_step().get('active') and self.manual_step().get('reason') == 'duration_elapsed')
        self.assertEqual(self.manual_step()['status'], 'finished')
        self.assertGreaterEqual(len(self.commands()) - count, 4, 'manual axes were not refreshed at the timer rate')
        self.assertEqual((self.commands()[-1]['lx'], self.commands()[-1]['ly'], self.commands()[-1]['rx']), (0., 0., 0.),
                         'step did not end with an explicit neutral packet')
        self.assertGreater(self.states[-1]['preempted_commands'], 0)
        replay_accepted, replay = self.send_step('step-1', ly=.4, duration=.3)
        self.assertTrue(replay['replayed'] and replay['status'] == 'finished', 'a retried ID must not move again')
        count = len(self.commands())
        self.send_command()
        self.until(lambda: len(self.commands()) == count + 1)
        self.assertAlmostEqual(self.commands()[-1]['ly'], .575, places=5)

        self.assertTrue(self.send_step('step-2', duration=2.)[0])
        self.until(lambda: self.manual_step().get('active') and self.manual_step()['request_id'] == 'step-2')
        self.assertFalse(self.cancel_step(owner='bob')[0], 'another owner stopped the step')
        barrier = self.states[-1]['queue_barrier_wall_ns']
        cancelled, body = self.cancel_step()
        self.assertTrue(cancelled and body['manual_step_cancelled'], body)
        self.until(lambda: not self.manual_step().get('active') and self.manual_step().get('status') == 'cancelled')
        self.until(lambda: self.commands()[-1]['ly'] == 0.)
        self.assertGreaterEqual(self.states[-1]['queue_barrier_wall_ns'], barrier)

        self.assertTrue(self.send_step('step-3', duration=2.)[0])
        self.until(lambda: self.manual_step().get('active') and self.manual_step()['request_id'] == 'step-3')
        self.status_flags = 16 | 1 | 2
        self.until(lambda: not self.manual_step().get('active') and self.manual_step().get('reason') == 'manual_takeover')
        self.assertEqual(self.manual_step()['status'], 'interrupted')
        self.sdk_ready()

        accepted, body = self.send_step('step-4', duration=2.)
        self.assertTrue(accepted, body)
        self.until(lambda: self.manual_step().get('active') and self.manual_step()['request_id'] == 'step-4')
        response = self.call(self.pause_client, Trigger.Request())
        self.assertTrue(response.success, response.message)
        self.until(lambda: not self.manual_step().get('active') and self.manual_step().get('reason') == 'paused')
        self.until(lambda: any(packet['kind'] == 4 for packet in self.packets))  # pause forwarded to the SDK
        self.assertFalse(self.send_step('step-5')[0], 'a paused bridge accepted a direct move')

    def test_manual_sequence_switches_segments_without_a_neutral_packet(self):
        self.sdk_ready()
        count = len(self.commands())
        accepted, body = self.send_step('chain', segments=[(0., 0., .5, .3), (0., .6, 0., .3), (-.4, 0., 0., .3)])
        self.assertTrue(accepted, body)
        self.until(lambda: self.manual_step().get('request_id') == 'chain' and self.manual_step().get('segment_count') == 3)
        seen = set()
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline and not (self.manual_step().get('status') == 'finished'):
            if self.manual_step().get('active'):
                seen.add(self.manual_step().get('segment_index'))
            self.spin(.02)
        self.assertEqual(self.manual_step().get('reason'), 'duration_elapsed')
        packets = [(packet['lx'], packet['ly'], packet['rx']) for packet in self.commands()[count:]]
        self.assertEqual(packets[-1], (0., 0., 0.), 'sequence did not end with an explicit neutral packet')
        moving = packets[:-1]
        self.assertNotIn((0., 0., 0.), moving, 'a neutral packet was sent between segments')
        order = []
        for axes in moving:
            if not order or order[-1] != axes:
                order.append(axes)
        expected = [(0., 0., .5), (0., .6, 0.), (-.4, 0., 0.)]
        self.assertEqual([tuple(round(value, 6) for value in axes) for axes in order], expected,
                         'segments were not executed once each, in order')
        self.assertIn(2, seen, 'bridge never reported the last segment')

    def test_official_parameters_encode_velocity_linearly(self):
        self.stop_adapter()
        self.start_adapter('navigation_bridge_official.yaml')
        self.until(lambda: self.command_pub.get_subscription_count() > 0)
        count = len(self.commands())
        deadline = time.monotonic() + 3
        while len(self.commands()) == count and time.monotonic() < deadline:
            self.send_command(vx=.3)
            self.spin(.04)
        self.assertGreater(len(self.commands()), count, 'the official parameter file was not accepted')
        last = self.commands()[-1]
        # 0.3 m/s of a 0.6 m/s forward maximum, no deadband; 0.1 rad/s left of 0.8.
        self.assertAlmostEqual(last['ly'], .5, places=5)
        self.assertAlmostEqual(last['rx'], -.125, places=5)

    def test_adapter_restart_needs_no_retired_sender_identity(self):
        self.send_command()
        self.until(lambda: len(self.commands()) == 1)
        previous_sequence = self.commands()[-1]['sequence']
        self.stop_adapter()
        self.start_adapter()
        self.until(lambda: self.command_pub.get_subscription_count() > 0)
        count = len(self.commands())
        deadline = time.monotonic() + 3
        while len(self.commands()) == count and time.monotonic() < deadline:
            self.send_command()
            self.spin(.04)
        self.assertGreater(len(self.commands()), count)
        self.assertGreater(self.commands()[-1]['sequence'], previous_sequence)


if __name__ == '__main__':
    unittest.main()
