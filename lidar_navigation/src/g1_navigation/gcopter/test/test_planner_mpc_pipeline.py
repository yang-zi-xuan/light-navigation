#!/usr/bin/env python3
"""在回环 DDS 中用空闲 SDF 验证实际 GCOPTER 到 MPC 的 ROS 消息链路。"""
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time


def stop_processes(processes):
    """只向本次 start_new_session 创建的进程组发送退出信号。"""
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        for process in processes.values():
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                pass
        for process in processes.values():
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                if sig == signal.SIGKILL:
                    raise
        if all(process.poll() is not None for process in processes.values()):
            # ros2 run 的父进程退出后，清理仍留在同一测试进程组中的节点。
            for process in processes.values():
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            return


def validate_trajectory(message):
    """检查 MPC 消费的 MINCO 结构、map 坐标和有限 PVA，时间单位为 s。"""
    assert message.header.frame_id == "map", "Trajectory frame must be map"
    assert message.piece_n > 0, "Trajectory has no pieces"
    assert len(message.times) == message.piece_n, "Wrong piece duration count"
    assert len(message.points) == message.piece_n - 1, "Wrong control point count"
    assert len(message.is_point_spacious) == len(message.points), "Wrong spacious flag count"
    assert all(math.isfinite(t) and t > 0.0 for t in message.times), "Invalid duration"
    assert math.isfinite(sum(message.times)), "Non-finite total duration"
    for values in (message.head_position, message.head_velocity, message.head_acceleration,
                   message.tail_position, message.tail_velocity, message.tail_acceleration):
        assert all(math.isfinite(value) for value in values), "Non-finite trajectory PVA"
    assert all(math.isfinite(value) for point in message.points
               for value in (point.x, point.y, point.z)), "Non-finite control point"


def main():
    # ROS imports 和 DDS 设置仅在直接执行时生效，保持无 ROS 环境下的测试收集可用。
    os.environ["ROS_DOMAIN_ID"] = "174"
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    os.environ["CYCLONEDDS_URI"] = (
        '<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress>'
        '<AllowMulticast>false</AllowMulticast></General><Discovery>'
        '<ParticipantIndex>auto</ParticipantIndex><Peers>'
        '<Peer Address="localhost"/></Peers></Discovery></Domain></CycloneDDS>'
    )

    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from plan_interfaces.msg import CmdVelOri, MincoTrajectory
    from rclpy.qos import qos_profile_sensor_data
    from sdf_interfaces.msg import SdfMap

    configs = {
        "planner": os.path.join(get_package_share_directory("g1_navigation_bringup"),
                                "config", "gcopter_param.yaml"),
        "mpc": os.path.join(get_package_share_directory("mpc_tracking"),
                            "config", "g1_mpc.yaml"),
    }
    rclpy.init()
    node = rclpy.create_node("g1_planner_mpc_pipeline_test")
    maps, trajectories, candidates, legacy = [], [], [], []
    node.create_subscription(OccupancyGrid, "/esdf_map", maps.append, 10)
    node.create_subscription(MincoTrajectory, "/minco_trajectory", trajectories.append, 20)
    node.create_subscription(TwistStamped, "/g1/mpc/map_velocity", candidates.append, 10)
    node.create_subscription(CmdVelOri, "/g1/cmd_vel_ori", legacy.append, 10)
    map_pub = node.create_publisher(SdfMap, "/sdf_map", 10)
    goal_pub = node.create_publisher(PoseStamped, "/g1/goal_pose", 1)
    odom_pub = node.create_publisher(Odometry, "/Odometry_to_base_link", qos_profile_sensor_data)
    logs, processes = {}, {}
    result = None

    def graph_state():
        return {
            "map_subscribers": map_pub.get_subscription_count(),
            "goal_subscribers": goal_pub.get_subscription_count(),
            "odom_subscribers": odom_pub.get_subscription_count(),
            "map_publishers": node.count_publishers("/esdf_map"),
            "trajectory_publishers": node.count_publishers("/minco_trajectory"),
            "trajectory_subscribers": node.count_subscribers("/minco_trajectory"),
            "candidate_publishers": node.count_publishers("/g1/mpc/map_velocity"),
            "legacy_publishers": node.count_publishers("/g1/cmd_vel_ori"),
        }

    def matched():
        graph = graph_state()
        return (all(value > 0 for value in graph.values())
                and graph["odom_subscribers"] >= 2 and graph["trajectory_subscribers"] >= 2)

    def spin(duration, until=None):
        deadline = time.monotonic() + duration
        next_odom_at = time.monotonic()
        while time.monotonic() < deadline:
            for name, process in processes.items():
                assert process.poll() is None, "{} exited: {}".format(name, process.returncode)
            now = time.monotonic()
            if now >= next_odom_at:
                odom = Odometry()
                odom.header.stamp = node.get_clock().now().to_msg()
                odom.header.frame_id = "map"
                odom.child_frame_id = "g1_lidar_base"
                odom.pose.pose.orientation.w = 1.0
                odom_pub.publish(odom)
                next_odom_at = now + 0.02
            # 持续消费两个 100 Hz 输出，50 Hz 里程计独立计时，避免回调积压。
            rclpy.spin_once(node, timeout_sec=0.005)
            if until is not None and until():
                return True
        return False

    def have_moving_candidate():
        return any(math.hypot(msg.twist.linear.x, msg.twist.linear.y) > 1e-6
                   for msg in candidates)

    try:
        for name, package, executable in (
                ("planner", "gcopter", "global_planning"),
                ("mpc", "mpc_tracking", "mpc_tracking")):
            logs[name] = tempfile.TemporaryFile(mode="w+", encoding="utf-8")
            processes[name] = subprocess.Popen(
                ["ros2", "run", package, executable, "--ros-args",
                 "--params-file", configs[name]],
                stdout=logs[name], stderr=subprocess.STDOUT, start_new_session=True,
            )

        assert spin(10.0, matched), "DDS endpoints did not match within 10 s"
        sdf = SdfMap()
        sdf.initialize = True
        sdf.map_size.x = 200
        sdf.map_size.y = 200
        sdf.origin.x = -5.0
        sdf.origin.y = -5.0
        sdf.scale = 0.05
        # 有限正值表示明确空闲区域；索引为 ix + iy * map_size.x，距离单位 m。
        sdf.sdf = [5.0] * (sdf.map_size.x * sdf.map_size.y)
        map_pub.publish(sdf)
        assert spin(5.0, lambda: bool(maps)), "Planner did not acknowledge SDF within 5 s"
        assert maps[-1].header.frame_id == "map", "Wrong ESDF frame"
        assert maps[-1].info.width == 200 and maps[-1].info.height == 200, "Wrong ESDF size"
        assert len(maps[-1].data) == 40000, "Wrong ESDF cell count"
        assert all(value == 1 for value in maps[-1].data), "ESDF is not the supplied free map"

        # 单次 volatile 目标在 DDS 匹配、地图回执及持续里程计输入后发布。
        spin(0.2)
        goal = PoseStamped()
        goal.header.stamp = node.get_clock().now().to_msg()
        goal.header.frame_id = "map"
        goal.pose.position.x = 2.0
        goal.pose.orientation.w = 1.0
        goal_pub.publish(goal)
        assert spin(20.0, lambda: trajectories and have_moving_candidate() and legacy), \
            "No trajectory and moving MPC candidate within 20 s"
        spin(0.3)

        for trajectory in trajectories:
            validate_trajectory(trajectory)
        for message in candidates:
            assert message.header.frame_id == "map", "Wrong velocity candidate frame"
            twist = message.twist
            assert all(math.isfinite(value) for value in (
                twist.linear.x, twist.linear.y, twist.linear.z,
                twist.angular.x, twist.angular.y, twist.angular.z)), "Non-finite candidate"
        assert all(msg.f_x == 0.0 and msg.f_y == 0.0 and msg.tau_z == 0.0 for msg in legacy), \
            "Observation output contains force or torque"
        result = {
            "result": "passed", "domain": 174, "goal_messages": 1,
            "trajectory_samples": len(trajectories),
            "trajectory_pieces": trajectories[-1].piece_n,
            "trajectory_duration_s": sum(trajectories[-1].times),
            "candidate_samples": len(candidates), "legacy_samples": len(legacy),
            "checks": ["sdf_acknowledged", "single_goal", "valid_minco_trajectory",
                       "finite_nonzero_velocity", "map_frame", "zero_force"],
        }
    except Exception as error:
        print(json.dumps({
            "result": "failed", "error": str(error), "dds": graph_state(),
            "nodes": node.get_node_names_and_namespaces(), "map_samples": len(maps),
            "trajectory_samples": len(trajectories), "candidate_samples": len(candidates),
            "legacy_samples": len(legacy),
            "process_returncodes": {name: process.poll() for name, process in processes.items()},
        }), file=sys.stderr)
        raise
    finally:
        try:
            stop_processes(processes)
        finally:
            for name, log in logs.items():
                if result is None:
                    log.seek(0)
                    print(name + " process log:\n" + log.read()[-16000:], file=sys.stderr)
                log.close()
            node.destroy_node()
            rclpy.shutdown()
    print(json.dumps(result))


if __name__ == "__main__":
    main()
