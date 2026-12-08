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
    from rclpy.qos import qos_profile_sensor_data
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from std_msgs.msg import String, UInt64
    from std_srvs.srv import Trigger
    from plan_interfaces.msg import CmdVelOri
    ROS_READY = True
except ImportError:
    ROS_READY = False

PACKET = struct.Struct('<IHHIIQffffHHI')
STATUS = struct.Struct('<IHHQQQIIqqBBHhh')
IPC_VERSION = 4
MANUAL_CANCEL_SUPPORTED = 128
MANUAL_CANCEL_PENDING = 256
MANUAL_CANCEL_ACK_KIND = 14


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
        self.peer = None
        self.running = True
        self.worker = threading.Thread(target=self.receive, daemon=True)
        self.worker.start()
        rclpy.init()
        self.initialized = True
        self.node = rclpy.create_node('bridge_simulated_input')
        self.command_pub = self.node.create_publisher(CmdVelOri, '/g1/cmd_vel_ori', qos_profile_sensor_data)
        self.manual_ack_pub = self.node.create_publisher(UInt64, '/g1/navigation/manual_cancel_ack', 1)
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
                if fields[2] == 3 and self.reply_to_resume:
                    # Resume acknowledgment has no Fusion flag or matching epoch.
                    self.receiver.sendto(STATUS.pack(0x47314E42, IPC_VERSION, STATUS.size, 111, 222,
                                                     fields[5], 16 | 32, 0, 0, 1, 1, 5, 0, 0, 0), peer)

    def start_adapter(self):
        from astra_locomotion.policy_config import navigation_speed_limits
        self.encoder, _ = navigation_speed_limits()
        encoder_args = [arg for key, value in self.encoder.items()
                        for arg in ('-p', f'encoder.{key}:={value}')]
        binary = Path(get_package_prefix('navigation_bridge')) / 'lib/navigation_bridge/navigation_bridge_node'
        config = Path(get_package_share_directory('navigation_bridge')) / 'config/navigation_bridge.yaml'
        self.child = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(config), '-p', 'fusion_mode:=true',
                                       '-p', 'ipc.socket_path:=' + self.path, *encoder_args],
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

    def send_command(self, age=0., vx=.5, stamp=None):
        value = CmdVelOri()
        if stamp is None:
            stamp = self.node.get_clock().now().nanoseconds - int(age * 1e9)
        value.header.stamp.sec, value.header.stamp.nanosec = divmod(stamp, 1000000000)
        # Metadata deliberately does not match any manager or SDK session.
        value.fusion_valid = False
        value.map_session_id = 'unrelated-session'
        value.control_epoch, value.generation = 999, 999
        value.v_x, value.v_y, value.v_yaw, value.ori_yaw = vx, 0., .1, 0.
        self.command_pub.publish(value)

    def test_no_sdk_status_or_manager_lease_but_explicit_pause_and_original_validation_remain(self):
        self.send_command()
        self.until(lambda: len(self.commands()) == 1)
        first = self.commands()[0]
        self.assertEqual((first['version'], first['size']), (IPC_VERSION, 48))
        deadband = self.encoder['deadband']
        self.assertAlmostEqual(first['ly'], deadband + (1 - deadband) * .5 / self.encoder['forward_speed_mps'],
                               places=5)
        # The fake SDK never answers queries, and no manager control has been sent.
        self.spin(.65)
        self.send_command()
        self.until(lambda: len(self.commands()) == 2)
        self.assertGreater(self.commands()[-1]['sequence'], first['sequence'])

        self.assertTrue(self.call(self.pause_client, Trigger.Request()).success)
        self.until(lambda: any(packet['kind'] == 4 for packet in self.packets))
        count = len(self.commands())
        self.send_command()
        self.spin(.15)
        self.assertEqual(len(self.commands()), count, 'explicit pause no longer blocks forwarding')

        self.reply_to_resume = True
        reply = self.call(self.resume_client, Trigger.Request())
        self.assertTrue(reply.success, reply.message)
        self.until(lambda: self.states and self.states[-1]['sink'] == 'stick')
        self.assertEqual(self.states[-1]['controller_state'], 'unobserved')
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

    def call(self, client, request):
        self.until(client.service_is_ready)
        future = client.call_async(request)
        self.until(future.done)
        return future.result()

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

    def test_brief_takeover_and_matching_ack_fence_commands_from_the_old_path(self):
        def fake_status(flags, takeover_id, reason):
            self.receiver.sendto(STATUS.pack(0x47314E42, IPC_VERSION, STATUS.size, 111, 222, 0,
                                             flags, reason, takeover_id, 1, 1, 5, 0, 0, 0), self.peer)

        # A previous v4 SDK used this slot for the latest physical sample time.
        fake_status(16, 123, 0)
        self.until(lambda: self.states and self.states[-1].get('sdk_status_seen'))
        self.assertEqual(self.states[-1]['manual_takeover_id'], 0)
        self.assertFalse(self.states[-1]['manual_cancel_pending'])

        # The physical sample has already returned to neutral by the time of a poll.
        takeover_id = 987654321
        fake_status(MANUAL_CANCEL_SUPPORTED | MANUAL_CANCEL_PENDING, takeover_id, 4)
        self.until(lambda: self.states[-1].get('manual_takeover_id') == takeover_id)
        self.assertTrue(self.states[-1]['manual_cancel_pending'])
        self.assertFalse(self.states[-1]['remote_active'])

        self.until(lambda: self.manual_ack_pub.get_subscription_count() > 0)
        self.manual_ack_pub.publish(UInt64(data=takeover_id - 1))
        self.spin(.12)
        self.assertFalse(any(packet['kind'] == MANUAL_CANCEL_ACK_KIND for packet in self.packets))

        stamp_before_cancel = self.node.get_clock().now().nanoseconds
        self.manual_ack_pub.publish(UInt64(data=takeover_id))
        self.until(lambda: any(packet['kind'] == MANUAL_CANCEL_ACK_KIND and packet['sequence'] == takeover_id
                               for packet in self.packets))
        fake_status(MANUAL_CANCEL_SUPPORTED | 16, takeover_id, 0)
        self.until(lambda: not self.states[-1]['manual_cancel_pending'])
        self.assertEqual(self.states[-1]['manual_takeover_id'], takeover_id)

        self.send_command(stamp=stamp_before_cancel)
        self.spin(.12)
        self.assertEqual(self.commands(), [])
        self.send_command()
        self.until(lambda: len(self.commands()) == 1)


if __name__ == '__main__':
    unittest.main()
