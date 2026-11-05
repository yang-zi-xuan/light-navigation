"""Real planner with synthetic ROS inputs; no SDK or physical sensors."""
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
from plan_interfaces.msg import NavigationControl, NavigationGoal, NavigationEvent, MincoTrajectory
from rclpy.qos import QoSProfile, DurabilityPolicy
from sdf_interfaces.msg import SdfMap


def run(binary):
    assert int(os.environ.get('ROS_DOMAIN_ID', '0')) > 0, 'Requires isolated ROS domain'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1', 'Requires localhost ROS'
    config = str(Path(get_package_share_directory('g1_navigation_bringup')) / 'config/gcopter_param.yaml')
    rclpy.init()
    node = rclpy.create_node('planner_execution_compatibility_test')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    control_pub = node.create_publisher(NavigationControl, '/g1/navigation/control', latched)
    map_pub = node.create_publisher(SdfMap, '/sdf_map', latched)
    odom_pub = node.create_publisher(Odometry, '/Odometry_to_base_link', 5)
    goal_pub = node.create_publisher(NavigationGoal, '/g1/navigation/goal', 1)
    events, trajectories = [], []
    subscriptions = [node.create_subscription(NavigationEvent, '/g1/navigation/events', events.append, 20),
                     node.create_subscription(MincoTrajectory, '/minco_trajectory', trajectories.append, 10)]
    grid = SdfMap(); grid.header.frame_id = 'map'; grid.map_size.x = 100; grid.map_size.y = 100
    grid.origin.x = -10.; grid.origin.y = -10.; grid.scale = .25; grid.revision = 1; grid.sdf = [10.] * 10000
    odom = Odometry(); odom.header.frame_id = 'map'; odom.child_frame_id = 'g1_base_link'; odom.pose.pose.orientation.w = 1.

    def pump(seconds, send_inputs=False, control=None, until=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if control is not None:
                control_pub.publish(control)
            if send_inputs:
                stamp = node.get_clock().now().to_msg()
                grid.header.stamp = stamp; map_pub.publish(grid)
                odom.header.stamp = stamp; odom_pub.publish(odom)
            rclpy.spin_once(node, timeout_sec=.02)
            if until and until():
                return True
        return bool(until and until())

    def goal(goal_id, x, generation=0):
        request = NavigationGoal(); request.header.frame_id = 'map'
        # Neither source age nor map/control/generation metadata is a permit.
        request.header.stamp.sec = max(1, node.get_clock().now().nanoseconds // 1000000000 - 10)
        request.map_session_id = 'old-unrelated-session'; request.control_epoch = 0; request.generation = generation
        request.goal_id = goal_id; request.x = float(x); request.has_yaw = False
        goal_pub.publish(request)

    log = tempfile.TemporaryFile(mode='w+')
    process = subprocess.Popen([binary, '--ros-args', '--params-file', config,
                                '-p', 'fusion_mode:=true', '-p', 'log.enable:=false'],
                               stdout=log, stderr=subprocess.STDOUT)
    try:
        assert pump(5, send_inputs=True, until=lambda: goal_pub.get_subscription_count() > 0), 'Planner discovery failed'
        pump(.2, send_inputs=True)
        # Cold start without a single control/LIO/SDF-observation message.
        goal('A', 3., generation=99)
        assert pump(15, until=lambda: any(item.goal_id == 'A' for item in trajectories)), 'Extra initial control/observation gate blocked A'
        # Cached geometry and odometry are valid planner inputs just as upstream.
        # Cross both removed freshness deadlines without publishing replacements.
        pump(2.2)
        goal('B', 4., generation=0)
        assert pump(15, until=lambda: any(item.goal_id == 'B' for item in trajectories)), 'Removed freshness or old-binding gate still blocked B'
        assert not [item for item in events if item.state == 'failed'], 'Ordinary replacement became a terminal failure'

        stopped = NavigationControl(enabled=False, reason='operator_pause')
        pump(.3, control=stopped)
        baseline = len(trajectories)
        goal('paused-goal', 5.)
        pump(.15)
        assert len(trajectories) == baseline, 'Explicit pause allowed a new trajectory'

        # Goal/control are separate topics: apply the already staged target
        # when its named enable arrives, with no goal retransmission.
        enabled = NavigationControl(enabled=True, reason='operator_resume', replacement_goal_id='paused-goal')
        pump(.1, control=enabled)
        assert pump(15, until=lambda: any(item.goal_id == 'paused-goal' for item in trajectories)), 'Goal-before-enable was silently lost'

        pump(.2, control=stopped)
        goal('cleared-by-second-pause', 6.)
        pump(.1)
        pump(.2, control=stopped)
        enabled.replacement_goal_id = 'cleared-by-second-pause'
        pump(.1, control=enabled)
        pump(.2)
        assert not any(item.goal_id == 'cleared-by-second-pause' for item in trajectories), 'Repeated pause did not clear the staged goal'

        # Enable is persistent, and a subsequent ordinary goal need not match
        # the prior command's ID or renew any control heartbeat.
        pump(.6)
        goal('C', 5.)
        assert pump(15, until=lambda: any(item.goal_id == 'C' for item in trajectories)), 'Control heartbeat timeout or old metadata blocked C'
        assert process.poll() is None, 'Planner crashed'
        print('ROS planner: no initial control/LIO/freshness/identity permits; cached inputs and old bindings accepted; pause, goal-before-enable and repeated-pause clear passed; no SDK started')
    except Exception:
        log.seek(0); print(log.read()[-6000:]); raise
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill(); process.wait()
        log.close(); node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    run(sys.argv[1])
