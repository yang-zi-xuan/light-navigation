"""Upstream queue planner with synthetic inputs in an isolated ROS domain."""
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from plan_interfaces.msg import NavigationGoal, MincoTrajectory
from rclpy.qos import QoSProfile, DurabilityPolicy
from sdf_interfaces.msg import SdfMap


def run(binary):
    assert int(os.environ.get('ROS_DOMAIN_ID', '0')) > 0, 'Requires isolated ROS domain'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1', 'Requires localhost ROS'
    config = str(Path(get_package_share_directory('g1_navigation_bringup')) / 'config/gcopter_param.yaml')
    rclpy.init()
    node = rclpy.create_node('planner_queue_compatibility_test')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    map_pub = node.create_publisher(SdfMap, '/sdf_map', 1)
    odom_pub = node.create_publisher(Odometry, '/Odometry_to_base_link', 5)
    goal_pub = node.create_publisher(NavigationGoal, '/g1/navigation/active_goal', latched)
    trajectories = []
    subscription = node.create_subscription(MincoTrajectory, '/minco_trajectory', trajectories.append, 10)
    grid = SdfMap(); grid.header.frame_id = 'map'; grid.map_size.x = 100; grid.map_size.y = 100
    grid.origin.x = -10.; grid.origin.y = -10.; grid.scale = .25; grid.revision = 1; grid.sdf = [10.] * 10000
    odom = Odometry(); odom.header.frame_id = 'map'; odom.child_frame_id = 'g1_base_link'; odom.pose.pose.orientation.w = 1.

    def pump(seconds, send_inputs=False, until=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if send_inputs:
                stamp = node.get_clock().now().to_msg()
                grid.header.stamp = stamp; map_pub.publish(grid)
                odom.header.stamp = stamp; odom_pub.publish(odom)
            rclpy.spin_once(node, timeout_sec=.02)
            if until and until():
                return True
        return bool(until and until())

    def goal(generation, x, active=True, has_yaw=False):
        request = NavigationGoal(); request.header.frame_id = 'map'
        request.header.stamp = node.get_clock().now().to_msg()
        request.session_id = 'queue'; request.generation = generation
        request.active = active; request.waypoint_id = str(generation)
        request.pose.position.x = float(x); request.pose.orientation.z = math.sin(.5)
        request.pose.orientation.w = math.cos(.5); request.queue_has_yaw = has_yaw
        goal_pub.publish(request)

    def planned(generation):
        return [t for t in trajectories if t.navigation_session == 'queue' and t.navigation_generation == generation]

    log = tempfile.TemporaryFile(mode='w+')
    process = subprocess.Popen([binary, '--ros-args', '--params-file', config,
                                '-p', 'queue.enabled:=true', '-p', 'log.enable:=false'],
                               stdout=log, stderr=subprocess.STDOUT)
    try:
        assert pump(5, until=lambda: goal_pub.get_subscription_count() > 0), 'Planner discovery failed'
        goal(1, 3.)
        assert pump(15, send_inputs=True, until=lambda: planned(1)), 'Queue goal sent before map/odom was lost'
        assert all(not t.has_terminal_yaw for t in planned(1)), 'Omitted terminal yaw was not preserved'
        # Use cached planner geometry as upstream does; no new freshness gate.
        pump(2.2)
        goal(2, 4.)
        assert pump(15, until=lambda: planned(2)), 'An extra observation or manager gate blocked planning'

        goal(3, 4., active=False)
        pump(.5)
        baseline = len(trajectories)
        goal(2, 5.)
        pump(.5)
        assert len(trajectories) == baseline, 'Old cancelled queue generation resumed planning'

        goal(4, 5., has_yaw=True)
        assert pump(15, until=lambda: planned(4)), 'Fresh queue generation failed to plan'
        assert all(t.has_terminal_yaw and abs(t.terminal_yaw - 1.) < 1e-6 for t in planned(4)), 'Explicit terminal yaw changed'
        print('queue planning, cancellation, cached geometry and optional yaw passed')
    except BaseException:
        log.seek(0)
        print(log.read()[-12000:], file=sys.stderr)
        raise
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill(); process.wait()
        log.close(); node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    run(sys.argv[1])
