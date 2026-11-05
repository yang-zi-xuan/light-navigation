"""Native queue -> real planner/tracker -> simulated odometry closed loop.

Requires RUN_ROS_NATIVE_CONTROL_TESTS=1, ROS_DOMAIN_ID=192,
ROS_LOCALHOST_ONLY=1 and an explicit loopback-only CycloneDDS configuration.
Only the local queue, observer, planner and tracker are launched. No SDK,
physical sensor, old fusion manager or hardware command transport is used.
"""
import concurrent.futures
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest


ENABLED = os.getenv('RUN_ROS_NATIVE_CONTROL_TESTS') == '1'
if ENABLED:
    import rclpy
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from nav_msgs.msg import Odometry, OccupancyGrid, Path as RosPath
    from std_msgs.msg import String
    from point_lio_enhance.msg import LioInfo
    from plan_interfaces.msg import CmdVelOri, MincoTrajectory, NavigationGoal, NavigationProgress
    from sdf_interfaces.msg import SdfMap
    sys.path.insert(0, str(Path(__file__).resolve().parents[5] / 'vln_demo'))
    from agent_harness.lidar_ros import LidarRosBridge


@unittest.skipUnless(ENABLED, 'requires explicit isolated native control opt-in')
class NativeControlPipeline(unittest.TestCase):
    def setUp(self):
        self.assertEqual(os.getenv('ROS_DOMAIN_ID'), '192')
        self.assertEqual(os.getenv('ROS_LOCALHOST_ONLY'), '1')
        self.assertEqual(os.getenv('RMW_IMPLEMENTATION'), 'rmw_cyclonedds_cpp')
        dds = os.getenv('CYCLONEDDS_URI', '')
        self.assertIn('<NetworkInterfaceAddress>lo</NetworkInterfaceAddress>', dds)
        self.assertIn('<AllowMulticast>false</AllowMulticast>', dds)
        self.assertIn('127.0.0.1', dds)
        self.temp = tempfile.TemporaryDirectory(prefix='native-control-pipeline-')
        self.processes, self.logs = [], []
        self.addCleanup(self.cleanup)
        self.old_archive = os.environ.get('LONGAN_NAVIGATION_ARCHIVE_DIR')
        os.environ['LONGAN_NAVIGATION_ARCHIVE_DIR'] = self.temp.name
        self.x = self.y = self.yaw = 0.0
        self.last_command = None
        self.command_received = 0.0
        self.simulated = time.monotonic()
        self.commands, self.trajectories, self.progress, self.paths = [], [], [], []
        self.goals, self.states, self.controller_states = [], [], []
        rclpy.init()
        self.node = rclpy.create_node('native_control_pipeline_fixture')
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=1)
        self.bridge = LidarRosBridge(self.node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(NavigationGoal, '/g1/navigation/active_goal', self.goals.append, latched)
        self.node.create_subscription(NavigationProgress, '/g1/navigation/progress', self.progress.append, 10)
        self.node.create_subscription(MincoTrajectory, '/minco_trajectory', self.trajectories.append, 10)
        self.node.create_subscription(RosPath, '/g1/controller/reference_path', self.paths.append, latched)
        self.node.create_subscription(CmdVelOri, '/g1/cmd_vel_ori', self.command, 20)
        self.node.create_subscription(String, '/g1/navigation/state',
                                      lambda msg: self.states.append(json.loads(msg.data)), 10)
        self.node.create_subscription(String, '/g1/controller/status',
                                      lambda msg: self.controller_states.append(json.loads(msg.data)), 10)
        self.odom = self.node.create_publisher(Odometry, '/Odometry_to_base_link', qos_profile_sensor_data)
        self.grid = self.node.create_publisher(OccupancyGrid, '/g1/navigation/local_grid', qos_profile_sensor_data)
        self.lio = self.node.create_publisher(LioInfo, '/point_lio_enhance/lio_info', qos_profile_sensor_data)
        self.sdf = self.node.create_publisher(SdfMap, '/sdf_map', latched)
        self.node.create_timer(.02, self.feed_pose)
        self.node.create_timer(.1, self.feed_map)
        self.start('navigation_bridge', 'waypoint_queue', [],
                   '-p', 'codex_adapter:=true', '-p', 'queue.preview_enabled:=false')
        self.start('lidar_fusion', 'navigation_manager', [])
        bringup = Path(get_package_share_directory('g1_navigation_bringup')) / 'config'
        tracking = Path(get_package_share_directory('mpc_tracking')) / 'config'
        bridge = Path(get_package_share_directory('navigation_bridge')) / 'config'
        self.start('gcopter', 'global_planning', [bringup / 'gcopter_param.yaml'],
                   '-p', 'queue.enabled:=true', '-p', 'log.enable:=false')
        self.start('mpc_tracking', 'forward_path_tracking', [bringup / 'gcopter_param.yaml',
                   tracking / 'g1_mpc.yaml', tracking / 'mpc_param.yaml',
                   bridge / 'navigation_bridge.yaml', tracking / 'forward_tracking.yaml'],
                   '-p', 'queue.enabled:=true', '-p', 'log.enable:=false')
        self.until(lambda: bool(self.states and self.states[-1].get('pose') and
                                self.controller_states and self.sdf.get_subscription_count() >= 2), 20)

    def start(self, package, executable, parameter_files, *parameters):
        binary = Path(get_package_prefix(package)) / 'lib' / package / executable
        self.assertTrue(binary.is_file(), str(binary))
        arguments = [str(binary), '--ros-args']
        for parameter in parameter_files:
            self.assertTrue(parameter.is_file(), str(parameter))
            arguments.extend(['--params-file', str(parameter)])
        arguments.extend(parameters)
        log = open(Path(self.temp.name) / (executable + '.log'), 'w+')
        self.logs.append(log)
        self.processes.append(subprocess.Popen(arguments, stdout=log, stderr=subprocess.STDOUT,
                                               cwd=self.temp.name, env=os.environ.copy()))

    def command(self, message):
        self.assertTrue(all(math.isfinite(value) for value in (message.v_x, message.v_y, message.v_yaw)))
        self.last_command, self.command_received = message, time.monotonic()
        self.commands.append(message)

    def feed_pose(self):
        now = time.monotonic()
        dt, self.simulated = min(.05, now-self.simulated), now
        vx = vy = omega = 0.0
        if self.last_command is not None and now-self.command_received < .2:
            vx, vy, omega = self.last_command.v_x, self.last_command.v_y, self.last_command.v_yaw
            self.x += (math.cos(self.yaw)*vx-math.sin(self.yaw)*vy)*dt
            self.y += (math.sin(self.yaw)*vx+math.cos(self.yaw)*vy)*dt
            self.yaw = math.atan2(math.sin(self.yaw+omega*dt), math.cos(self.yaw+omega*dt))
        stamp = self.node.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id, odom.header.stamp = 'map', 'g1_base_link', stamp
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw/2)
        odom.pose.pose.orientation.w = math.cos(self.yaw/2)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = vx, vy
        odom.twist.twist.angular.z = omega
        self.odom.publish(odom)
        lio = LioInfo()
        lio.header.frame_id, lio.header.stamp, lio.tracking_valid = 'map', stamp, True
        self.lio.publish(lio)

    def feed_map(self):
        stamp = self.node.get_clock().now().to_msg()
        sdf = SdfMap()
        sdf.header.frame_id, sdf.header.stamp = 'map', stamp
        sdf.initialize, sdf.revision = True, 1
        sdf.map_size.x = sdf.map_size.y = 100
        sdf.scale, sdf.origin.x, sdf.origin.y = .1, -5.0, -5.0
        sdf.sdf = [10.0] * 10000
        self.sdf.publish(sdf)
        grid = OccupancyGrid()
        grid.header.frame_id, grid.header.stamp = 'map', stamp
        grid.info.width = grid.info.height = 100
        grid.info.resolution = .1
        grid.info.origin.position.x = grid.info.origin.position.y = -5.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * 10000
        self.grid.publish(grid)

    def until(self, predicate, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.02)
            if predicate():
                return
            if any(process.poll() is not None for process in self.processes):
                self.fail('isolated child exited: ' + self.diagnostics())
        self.fail('closed-loop timeout: ' + self.diagnostics())

    def diagnostics(self):
        parts = ['pose=' + repr((self.x, self.y, self.yaw)),
                 'controller=' + repr(self.controller_states[-3:]),
                 'queue=' + repr(self.states[-1:] and self.states[-1].get('active_goal'))]
        for log in self.logs:
            log.flush(); log.seek(0)
            parts.append(log.name + '\n' + log.read()[-6000:])
        return '\n'.join(parts)

    def rpc(self, **payload):
        future = self.pool.submit(self.bridge.request, payload)
        self.until(future.done)
        return future.result()

    def submit(self, identity, x, y, yaw=None):
        result = self.rpc(op='set_lidar_goal', owner_id='native-control-test', goal_id=identity,
                          map_session_id='', control_epoch=0, x=x, y=y,
                          has_yaw=yaw is not None, yaw=0.0 if yaw is None else yaw,
                          reason='isolated native closed-loop test')
        self.assertTrue(result.get('accepted'), result)
        return result

    def await_reached(self, identity, timeout=45):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            result = self.rpc(op='query_lidar_goal', goal_id=identity)
            if result.get('status') == 'reached':
                return result
            if result.get('status') in ('failed', 'cancelled', 'superseded'):
                self.fail(repr(result) + '\n' + self.diagnostics())
            next_query = time.monotonic()+.1
            self.until(lambda: time.monotonic() >= next_query, .5)
        self.fail('goal did not reach: ' + repr(result) + '\n' + self.diagnostics())

    def test_native_planning_tracking_and_terminal_yaw(self):
        first = self.submit('native-move', 1.5, 0.0)
        result = self.await_reached('native-move')
        self.assertEqual(result['map_session_id'], first['map_session_id'])
        self.assertTrue(any(message.v_x > .1 for message in self.commands))
        self.assertLess(math.hypot(self.x-1.5, self.y), .45)
        self.assertTrue(any(message.poses for message in self.paths))
        self.assertTrue(any(message.navigation_session and message.piece_n > 0
                            for message in self.trajectories))
        self.assertTrue(any(message.reached for message in self.progress))
        reached_events = len(self.progress)
        command_offset = len(self.commands)
        target_yaw = math.atan2(math.sin(self.yaw+.7), math.cos(self.yaw+.7))
        self.submit('native-terminal-yaw', self.x, self.y, target_yaw)
        self.await_reached('native-terminal-yaw')
        self.assertGreater(len(self.progress), reached_events)
        self.assertTrue(any(abs(message.v_yaw) > .05 for message in self.commands[command_offset:]))
        error = math.atan2(math.sin(self.yaw-target_yaw), math.cos(self.yaw-target_yaw))
        self.assertLess(abs(error), math.radians(16))
        self.assertTrue(any(message.has_terminal_yaw for message in self.trajectories))
        self.until(lambda: bool(self.last_command and abs(self.last_command.v_x) < 1e-6
                                and abs(self.last_command.v_yaw) < 1e-6))

    def cleanup(self):
        for process in self.processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for process in self.processes:
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill(); process.wait(timeout=2)
        if hasattr(self, 'bridge'):
            self.bridge.close()
        if hasattr(self, 'pool'):
            self.pool.shutdown(wait=True)
        if hasattr(self, 'node'):
            self.node.destroy_node()
        if ENABLED and rclpy.ok():
            rclpy.shutdown()
        for log in self.logs:
            log.close()
        if self.old_archive is None:
            os.environ.pop('LONGAN_NAVIGATION_ARCHIVE_DIR', None)
        else:
            os.environ['LONGAN_NAVIGATION_ARCHIVE_DIR'] = self.old_archive
        self.temp.cleanup()


if __name__ == '__main__':
    unittest.main()
