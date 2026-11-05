"""Actual ROS NavigationManager and LidarRosBridge with synthetic input only.

No planner, SDK bridge, sensor driver or production-domain connection is created.
Run only through test_codex_ros_queue.py in an isolated loopback ROS domain.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import struct
import sys
import threading


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--endpoint', required=True)
    args = parser.parse_args()
    if (os.environ.get('ROS_LOCALHOST_ONLY') != '1' or
            int(os.environ.get('ROS_DOMAIN_ID', '-1')) not in range(181, 191) or
            not args.endpoint.startswith('ipc:///tmp/')):
        raise SystemExit('isolated loopback ROS domain 181..190 and private /tmp IPC required')
    workspace = Path(__file__).resolve().parents[3]
    sys.path.insert(0, str(workspace / 'lidar_navigation/src/g1_navigation/lidar_fusion'))
    sys.path.insert(0, str(workspace / 'vln_demo'))
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import PointCloud2, PointField
    from point_lio_enhance.msg import LioInfo
    from plan_interfaces.msg import NavigationGoal, NavigationEvent
    import zmq
    from lidar_fusion.node import NavigationManager
    from agent_harness.lidar_ros import LidarRosBridge

    done = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: done.set())
    rclpy.init()
    manager = NavigationManager()
    fixture = Node('codex_isolated_queue_fixture')
    bridge = LidarRosBridge(fixture)
    epoch = [71]
    manual = [False]
    diagnostic_ready = [True]
    drop_observers = [False]
    goals = []
    bridge_pub = fixture.create_publisher(String, '/g1/navigation/bridge_state', 10)
    odom_pub = fixture.create_publisher(Odometry, '/Odometry_to_base_link', qos_profile_sensor_data)
    grid_pub = fixture.create_publisher(OccupancyGrid, '/g1/navigation/local_grid', qos_profile_sensor_data)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    esdf_pub = fixture.create_publisher(OccupancyGrid, '/esdf_map', latched)
    obstacles_pub = fixture.create_publisher(PointCloud2, '/dynamic_obstacles', qos_profile_sensor_data)
    lio_pub = fixture.create_publisher(LioInfo, '/point_lio_enhance/lio_info', qos_profile_sensor_data)
    event_pub = fixture.create_publisher(NavigationEvent, '/g1/navigation/events', 10)

    def feed():
        stamp = fixture.get_clock().now().to_msg()
        if not drop_observers[0]:
            bridge_pub.publish(String(data=json.dumps(dict(boot_id='isolated-fixture-' + str(epoch[0]), control_epoch=epoch[0],
                ready=diagnostic_ready[0] and not manual[0], manual_latched=manual[0], remote_active=manual[0],
                remote_fresh=manual[0], sdk_status_fresh=diagnostic_ready[0], reason='manual_takeover' if manual[0] else 'ready'))))
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = 'map', 'g1_base_link'
        odom.header.stamp = stamp
        odom.pose.pose.orientation.w = 1.
        odom_pub.publish(odom)
        if drop_observers[0]:
            return
        grid = OccupancyGrid()
        grid.header.frame_id, grid.header.stamp = 'map', stamp
        grid.info.width = grid.info.height = 20
        grid.info.resolution = .1
        grid.info.origin.orientation.w = 1.
        grid.info.origin.position.x = grid.info.origin.position.y = -1.
        grid.data = [0]*400
        grid_pub.publish(grid)
        grid.data = [1]*400
        esdf_pub.publish(grid)
        cloud = PointCloud2()
        cloud.header.frame_id, cloud.header.stamp = 'map', stamp
        cloud.width = cloud.height = 1
        cloud.fields = [PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
                        for index, name in enumerate(('x', 'y', 'z'))]
        cloud.point_step = cloud.row_step = 12
        cloud.is_dense = True
        cloud.data = struct.pack('<fff', .25, .25, .2)
        obstacles_pub.publish(cloud)
        lio = LioInfo()
        lio.header.frame_id, lio.header.stamp = 'map', stamp
        lio.tracking_valid = diagnostic_ready[0]
        lio_pub.publish(lio)

    def progress(goal, state):
        event = NavigationEvent()
        event.header.frame_id = 'map'
        event.header.stamp = fixture.get_clock().now().to_msg()
        for key in ('map_session_id', 'goal_id', 'generation', 'control_epoch'):
            setattr(event, key, getattr(goal, key))
        event.state, event.reason = state, 'synthetic execution feedback; no actuator'
        event_pub.publish(event)
        return event.header.stamp.sec * 1000000000 + event.header.stamp.nanosec

    def observe_goal(goal):
        goals.append(goal)
        progress(goal, 'tracking')

    fixture.create_subscription(NavigationGoal, '/g1/navigation/goal', observe_goal, 10)
    fixture.create_timer(.04, feed)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(manager)
    executor.add_node(fixture)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    socket = zmq.Context.instance().socket(zmq.REP)
    socket.setsockopt(zmq.LINGER, 0)
    socket.bind(args.endpoint)
    print('isolated ROS queue fixture ready', flush=True)
    try:
        while not done.is_set():
            if not socket.poll(100):
                continue
            request = socket.recv_json()
            op = request.get('op')
            if op == 'fixture_status':
                response = dict(ok=True, goal_count=len(goals), sdk_started=False, sensor_started=False,
                    last_goal=({key: getattr(goals[-1], key) for key in
                        ('goal_id', 'generation', 'control_epoch', 'x', 'y')} if goals else None))
            elif op == 'fixture_reached':
                target_id = request.get('goal_id')
                goal = (next((goal for goal in reversed(goals) if goal.goal_id == target_id), None)
                        if target_id else goals[-1] if goals else None)
                stamp_ns = progress(goal, 'reached') if goal is not None else None
                response = dict(ok=goal is not None, stamp_ns=stamp_ns)
            elif op == 'fixture_metadata':
                epoch[0] += 1
                diagnostic_ready[0] = False
                response = dict(ok=True, control_epoch=epoch[0])
            elif op == 'fixture_drop_observers':
                drop_observers[0] = bool(request.get('drop', True))
                response = dict(ok=True)
            elif op == 'fixture_manual':
                drop_observers[0] = False
                epoch[0] += 1
                manual[0] = True
                response = dict(ok=True, control_epoch=epoch[0])
            else:
                response = bridge.request(request)
            socket.send_json(response)
    finally:
        socket.close(0)
        executor.shutdown(timeout_sec=3)
        thread.join(3)
        manager.destroy_node()
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
