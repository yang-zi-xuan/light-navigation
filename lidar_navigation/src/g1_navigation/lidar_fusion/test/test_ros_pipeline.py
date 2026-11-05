"""Actual planner + tracker ROS transport test, with simulated pose only.

RUN_ROS_FUSION_PIPELINE=1 ROS_DOMAIN_ID=190 ROS_LOCALHOST_ONLY=1 python3
test_ros_pipeline.py -v. Requires the built/source overlay. Starts no native SDK,
low-level controller, sensor driver, or real robot command publisher.
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

import test_ros_contract as contract

ROS_READY = contract.ROS_READY

if ROS_READY:
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry, OccupancyGrid, Path as RosPath
    from point_lio_enhance.msg import LioInfo
    from plan_interfaces.msg import CmdVelOri, MincoTrajectory, NavigationEvent
    from sdf_interfaces.msg import SdfMap, SdfObservation


class RosPipeline(contract.RosContract):
    __unittest_skip__ = not (ROS_READY and os.getenv('RUN_ROS_FUSION_PIPELINE') == '1')
    __unittest_skip_why__ = 'requires explicit isolated planner-pipeline opt-in and built overlay'
    # The transport-only manual test lives in test_ros_contract.py.
    test_goal_identity_idempotence_manual_mapping_and_explicit_resume = None

    def setUp(self):
        self.assertEqual(os.getenv('ROS_DOMAIN_ID'), '190')
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        os.environ['CYCLONEDDS_URI'] = (
            '<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress>'
            '<AllowMulticast>false</AllowMulticast></General><Discovery>'
            '<ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>50</MaxAutoParticipantIndex>'
            '<Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>')
        self.y, self.yaw = 0.0, 0.0
        self.last_command, self.command_received = None, 0.0
        self.simulated = time.monotonic()
        self.trajectories, self.events, self.paths = [], [], []
        self.processes, self.logfiles = [], []
        self.artifacts = tempfile.TemporaryDirectory(prefix='lidar-fusion-pipeline-')
        self.addCleanup(self.cleanup_pipeline)
        super().setUp()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sdf_pub = self.fixture.create_publisher(SdfMap, '/sdf_map', latched)
        self.observation_pub = self.fixture.create_publisher(SdfObservation, '/g1/sdf_observation', 10)
        self.fixture.create_subscription(CmdVelOri, '/g1/cmd_vel_ori', self.command, 20)
        self.fixture.create_subscription(MincoTrajectory, '/minco_trajectory', self.trajectories.append, 20)
        self.fixture.create_subscription(NavigationEvent, '/g1/navigation/events', self.events.append, 50)
        self.fixture.create_subscription(RosPath, '/g1/navigation/active_path', self.paths.append, latched)
        bringup = Path(get_package_share_directory('g1_navigation_bringup')) / 'config'
        tracking = Path(get_package_share_directory('mpc_tracking')) / 'config'
        bridge = Path(get_package_share_directory('navigation_bridge')) / 'config'
        self.start('gcopter', 'global_planning', [bringup / 'gcopter_param.yaml'])
        self.start('mpc_tracking', 'forward_path_tracking', [bringup / 'gcopter_param.yaml',
                   tracking / 'g1_mpc.yaml', tracking / 'mpc_param.yaml',
                   bridge / 'navigation_bridge.yaml', tracking / 'forward_tracking.yaml'])
        # Wait for actual DDS subscribers, then provide several valid samples.
        self.until(lambda: self.sdf_pub.get_subscription_count() >= 2, timeout=10)
        time.sleep(.3)

    def start(self, package, executable, parameter_files):
        binary = Path(get_package_prefix(package)) / 'lib' / package / executable
        self.assertTrue(binary.is_file(), str(binary))
        arguments = [str(binary), '--ros-args']
        for parameter in parameter_files:
            arguments.extend(['--params-file', str(parameter)])
        arguments.extend(['-p', 'fusion_mode:=true', '-p', 'log.enable:=false'])
        logfile = open(Path(self.artifacts.name) / (executable + '.log'), 'w+')
        self.logfiles.append(logfile)
        process = subprocess.Popen(arguments, stdout=logfile, stderr=subprocess.STDOUT,
                                   env=os.environ.copy(), cwd=self.artifacts.name)
        self.processes.append(process)

    def tearDown(self):
        pass  # addCleanup also runs when discovery or process startup fails.

    def cleanup_pipeline(self):
        for process in getattr(self, 'processes', []):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for process in getattr(self, 'processes', []):
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2)
        if hasattr(self, 'executor'):
            super().tearDown()
        for logfile in self.logfiles:
            logfile.close()
        self.artifacts.cleanup()

    def until(self, predicate, timeout=8):
        try:
            super().until(predicate, timeout)
        except AssertionError:
            for logfile in getattr(self, 'logfiles', []):
                logfile.flush()
                logfile.seek(0)
                print('\n--- isolated process log ---\n' + logfile.read()[-20000:])
            print('RECENT EVENTS', [(m.goal_id, m.state, m.reason) for m in self.events[-20:]])
            raise

    def command(self, message):
        if message.fusion_valid and message.control_epoch == self.epoch:
            self.last_command, self.command_received = message, time.monotonic()

    def feed(self):
        now = time.monotonic()
        dt, self.simulated = min(.05, now-self.simulated), now
        vx = vy = omega = 0.0
        command = self.last_command
        if command is not None and now-self.command_received < .2 and not self.manual:
            vx, vy, omega = command.v_x, command.v_y, command.v_yaw
            self.x += (math.cos(self.yaw)*vx-math.sin(self.yaw)*vy)*dt
            self.y += (math.sin(self.yaw)*vx+math.cos(self.yaw)*vy)*dt
            self.yaw = math.atan2(math.sin(self.yaw+omega*dt), math.cos(self.yaw+omega*dt))
        stamp = self.fixture.get_clock().now().to_msg()
        bridge = dict(boot_id='contract-sdk', control_epoch=self.epoch, ready=not self.manual,
                      manual_latched=self.manual, remote_active=self.manual, remote_fresh=True)
        self.bridge_pub.publish(String(data=json.dumps(bridge)))
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id, odom.header.stamp = 'map', 'g1_base_link', stamp
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw/2)
        odom.pose.pose.orientation.w = math.cos(self.yaw/2)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = vx, vy
        odom.twist.twist.angular.z = omega
        self.odom_pub.publish(odom)
        grid = OccupancyGrid()
        grid.header.frame_id, grid.header.stamp = 'map', stamp
        grid.info.width, grid.info.height, grid.info.resolution = 2, 2, .1
        grid.info.origin.orientation.w, grid.data = 1.0, [100, 0, -1, 100]
        self.grid_pub.publish(grid)
        lio = LioInfo()
        lio.header.frame_id, lio.header.stamp, lio.tracking_valid = 'map', stamp, True
        self.lio_pub.publish(lio)
        if hasattr(self, 'sdf_pub'):
            sdf = SdfMap()
            sdf.header.frame_id, sdf.header.stamp = 'map', stamp
            sdf.initialize, sdf.revision = True, 1
            sdf.map_size.x, sdf.map_size.y, sdf.scale = 100, 100, .1
            sdf.origin.x, sdf.origin.y = -5.0, -5.0
            sdf.sdf = [10.0]*10000
            self.sdf_pub.publish(sdf)
            observation = SdfObservation()
            observation.header.frame_id, observation.header.stamp, observation.revision = 'map', stamp, 1
            self.observation_pub.publish(observation)

    def submit_pose(self, goal_id, x, y, yaw=None):
        from plan_interfaces.srv import SubmitNavigationGoal
        request = SubmitNavigationGoal.Request()
        request.owner_id, request.goal_id = 'contract-task', goal_id
        request.map_session_id = self.states[-1]['map_session_id']
        request.control_epoch = self.epoch
        request.x, request.y = x, y
        request.has_yaw, request.yaw = yaw is not None, yaw or 0.0
        request.reason = 'isolated pipeline acceptance'
        response = self.call(self.submit_client, request)
        self.assertTrue(response.accepted, response.result_json)
        return json.loads(response.result_json)

    def await_goal(self, goal_id, state, timeout=30):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            record = self.query(goal_id)
            if record.get('status') in ('failed', 'cancelled'):
                for logfile in self.logfiles:
                    logfile.flush()
                    logfile.seek(0)
                    print('\n--- failed isolated process log ---\n' + logfile.read()[-20000:])
                self.fail('Pipeline target failed: ' + str(record))
            for process in self.processes:
                self.assertIsNone(process.poll(), 'isolated planner/controller exited')
            if record.get('status') == state:
                return record
            time.sleep(.04)
        self.until(lambda: False, timeout=.01)

    def test_actual_planning_tracking_and_stationary_goals(self):
        self.submit_pose('move', 1.5, 0.0)
        self.await_goal('move', 'reached')
        self.assertTrue(any(m.goal_id == 'move' for m in self.trajectories))
        self.assertTrue(any(m.goal_id == 'move' and m.state == 'tracking' for m in self.events))
        self.assertTrue(any(m.poses for m in self.paths))
        # Same XY is also a valid stop/observe decision, without a yaw request.
        point = self.states[-1]['pose']
        self.submit_pose('same-xy', point['x'], point['y'])
        self.await_goal('same-xy', 'reached')
        self.assertTrue(any(m.goal_id == 'same-xy' and not m.has_terminal_yaw for m in self.trajectories))
        # Then request a stationary turn through the actual terminal-yaw branch.
        point = self.states[-1]['pose']
        target_yaw = math.atan2(math.sin(point['yaw']+.7), math.cos(point['yaw']+.7))
        self.submit_pose('same-xy-yaw', point['x'], point['y'], target_yaw)
        self.await_goal('same-xy-yaw', 'reached')
        self.assertTrue(any(m.goal_id == 'same-xy-yaw' and m.has_terminal_yaw for m in self.trajectories))
        error = math.atan2(math.sin(self.yaw-target_yaw), math.cos(self.yaw-target_yaw))
        self.assertLess(abs(error), math.radians(16))


if __name__ == '__main__':
    unittest.main()
