#!/usr/bin/env python3
"""用隔离 ROS domain 验证 MPC 计算与失效输入，不启动模拟器或机器人控制。"""
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

# 限制测试参与者只使用本机回环，避免订阅实际雷达或向其 domain 发布合成数据。
os.environ["ROS_DOMAIN_ID"] = "173"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["CYCLONEDDS_URI"] = (
    '<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress>'
    '<AllowMulticast>false</AllowMulticast></General><Discovery>'
    '<ParticipantIndex>auto</ParticipantIndex><Peers>'
    '<Peer Address="localhost"/></Peers></Discovery></Domain></CycloneDDS>'
)

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from plan_interfaces.msg import CmdVelOri, MincoTrajectory
from rclpy.qos import qos_profile_sensor_data


def main():
    """在正常轨迹、消息失活和错误 frame 下检查实际 ROS 输出。"""
    rclpy.init()
    node = rclpy.create_node("g1_mpc_observation_test")
    outputs = []
    legacy = []
    node.create_subscription(TwistStamped, "/g1/mpc/map_velocity", outputs.append, 10)
    node.create_subscription(CmdVelOri, "/g1/cmd_vel_ori", legacy.append, 10)
    odom_pub = node.create_publisher(Odometry, "/Odometry_to_base_link", qos_profile_sensor_data)
    traj_pub = node.create_publisher(MincoTrajectory, "/minco_trajectory", 10)
    config = os.path.join(get_package_share_directory("mpc_tracking"), "config", "g1_mpc.yaml")
    log = tempfile.TemporaryFile(mode="w+")
    process = subprocess.Popen(
        ["ros2", "run", "mpc_tracking", "mpc_tracking", "--ros-args", "--params-file", config],
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )

    def spin(duration, publish_odom=False, frame="g1_lidar_base", until_condition=None):
        deadline = time.monotonic() + duration
        next_odom_at = time.monotonic()
        while time.monotonic() < deadline:
            if process.poll() is not None:
                log.seek(0)
                raise AssertionError("MPC exited: " + log.read()[-4000:])
            current_time = time.monotonic()
            if publish_odom and current_time >= next_odom_at:
                odom = Odometry()
                odom.header.stamp = node.get_clock().now().to_msg()
                odom.header.frame_id = "map"
                odom.child_frame_id = frame
                odom.pose.pose.orientation.w = 1.0
                odom_pub.publish(odom)
                next_odom_at = current_time + 0.02
            # 回调持续消费两个 100 Hz 候选流，20 ms 发包周期单独计时。
            rclpy.spin_once(node, timeout_sec=0.005)
            if until_condition is not None and until_condition():
                return True
        return False

    def zero_candidate_after(stamp_ns):
        for message in reversed(outputs):
            message_ns = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            if message_ns <= stamp_ns:
                continue
            twist = message.twist
            if all(value == 0.0 for value in (
                    twist.linear.x, twist.linear.y, twist.linear.z,
                    twist.angular.x, twist.angular.y, twist.angular.z)):
                return True
        return False

    def trajectory():
        msg = MincoTrajectory()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.head_position = [0.0, 0.0, 0.0]
        msg.tail_position = [2.0, 0.0, 0.0]
        msg.piece_n = 1
        msg.times = [4.0]
        traj_pub.publish(msg)

    try:
        # 轨迹为 volatile 单次消息，先确认实际 DDS 匹配，避免启动发现阶段丢掉唯一输入。
        discovery_deadline = time.monotonic() + 10.0
        while time.monotonic() < discovery_deadline:
            spin(0.1, True)
            if (odom_pub.get_subscription_count() > 0 and traj_pub.get_subscription_count() > 0
                    and node.count_publishers("/g1/mpc/map_velocity") > 0
                    and node.count_publishers("/g1/cmd_vel_ori") > 0):
                break
        else:
            raise AssertionError("MPC DDS publishers/subscribers did not match")
        trajectory()
        spin(1.0, True)
        assert outputs, "No standard velocity candidate"
        moving = [m for m in outputs if abs(m.twist.linear.x) > 1e-6]
        assert moving, "Valid straight trajectory produced no forward candidate"
        assert all(m.header.frame_id == "map" for m in outputs), "Wrong candidate frame"
        assert all(math.isfinite(m.twist.linear.x) for m in outputs), "Non-finite candidate"
        assert legacy and all(m.f_x == 0.0 and m.f_y == 0.0 and m.tau_z == 0.0 for m in legacy)
        stale_phase_stamp = node.get_clock().now().nanoseconds
        assert spin(0.9, until_condition=lambda: zero_candidate_after(stale_phase_stamp)), \
            "Stale odometry did not produce a new zero candidate within 0.9 s"
        spin(0.3, True)
        trajectory()
        spin(0.4, True)
        invalid_frame_stamp = node.get_clock().now().nanoseconds
        assert spin(0.3, True, frame="unverified_torso",
                    until_condition=lambda: zero_candidate_after(invalid_frame_stamp)), \
            "Wrong child frame did not produce a new zero candidate within 0.3 s"
        print(json.dumps({"result": "passed", "domain": 173, "candidate_samples": len(outputs),
                          "checks": ["trajectory_candidate", "map_frame", "zero_force",
                                     "odometry_expiry", "wrong_child_frame"]}))
    except Exception:
        print(json.dumps({"candidate_samples": len(outputs), "legacy_samples": len(legacy),
                          "odom_subscribers": odom_pub.get_subscription_count(),
                          "trajectory_subscribers": traj_pub.get_subscription_count(),
                          "candidate_publishers": node.count_publishers("/g1/mpc/map_velocity"),
                          "nodes": node.get_node_names_and_namespaces(),
                          "process_returncode": process.poll()}), file=sys.stderr)
        log.seek(0)
        print("MPC process log:\n" + log.read()[-12000:], file=sys.stderr)
        raise
    finally:
        os.killpg(process.pid, signal.SIGINT) if process.poll() is None else None
        try:
            process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5.0)
        log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
