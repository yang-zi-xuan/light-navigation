"""Isolated localhost ROS acceptance for queue persistence and manual-step receipts.

Run after sourcing the built workspace with ROS_DOMAIN_ID=228,
ROS_LOCALHOST_ONLY=1 and the robot's RMW_IMPLEMENTATION=rmw_cyclonedds_cpp on
loopback (see scripts/test_fusion_offline.sh): under Foxy's default FastDDS the
reader does not see the restarted node after the kill and the test stalls. No SDK bridge, planner, tracker or physical robot: the
odometry and the actuator bridge state are synthetic and never leave this domain.
"""
import json
import math
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from plan_interfaces.msg import NavigationGoal, NavigationQueueState, ManualSegment, ManualStep
from plan_interfaces.srv import (ManageFusionWaypointQueue, QueryNavigationGoal, CancelNavigationGoal,
                                 ManualStep as ManualStepService)
from ament_index_python.packages import get_package_prefix


def main():
    assert os.environ.get("ROS_DOMAIN_ID") == "228", "Requires isolated ROS_DOMAIN_ID=228"
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1", "Requires localhost-only discovery"
    rclpy.init()
    node = rclpy.create_node("queue_restore_acceptance")
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    goals, adapter, steps = [], [], []
    node.create_subscription(NavigationGoal, "/g1/navigation/active_goal", goals.append, latched)
    node.create_subscription(NavigationQueueState, "/g1/navigation/queue_state", lambda _: None, latched)
    node.create_subscription(String, "/g1/navigation/adapter_state", lambda m: adapter.append(json.loads(m.data)), latched)
    node.create_subscription(ManualStep, "/g1/navigation/manual_step", steps.append,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
    odom = node.create_publisher(Odometry, "/Odometry_to_base_link", qos_profile_sensor_data)
    bridge = node.create_publisher(String, "/g1/navigation/bridge_state", latched)
    manage = node.create_client(ManageFusionWaypointQueue, "/g1/navigation/manage_queue_v2")
    query = node.create_client(QueryNavigationGoal, "/g1/navigation/query")
    cancel = node.create_client(CancelNavigationGoal, "/g1/navigation/cancel")
    step = node.create_client(ManualStepService, "/g1/navigation/manual_step")
    children, logs, checks = [], [], []
    store = Path(tempfile.mkdtemp(prefix="queue_restore_")) / "goal_queue.json"
    pose = {"x": 1.0, "y": 0.0, "yaw": 0.0}

    def start():
        log = tempfile.TemporaryFile(mode="w+"); logs.append(log)
        path = str(Path(get_package_prefix("navigation_bridge")) / "lib" / "navigation_bridge" / "waypoint_queue")
        process = subprocess.Popen([path, "--ros-args", "-p", "codex_adapter:=true", "-p", "queue.preview_enabled:=false",
                                    "-p", "queue.store_path:=" + str(store)],
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        children.append(process)
        return process

    def stop(process):
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=5)
        children.remove(process)

    def spin(seconds=0.2, until=lambda: False, publish_odom=True):
        deadline = time.monotonic() + seconds
        next_odom = 0.0
        while time.monotonic() < deadline:
            for process in children:
                assert process.poll() is None, "Isolated child exited"
            now = time.monotonic()
            if publish_odom and now >= next_odom:
                sample = Odometry(); sample.header.frame_id = "map"; sample.child_frame_id = "g1_base_link"
                sample.header.stamp = node.get_clock().now().to_msg()
                sample.pose.pose.position.x = pose["x"]; sample.pose.pose.position.y = pose["y"]
                sample.pose.pose.orientation.z = math.sin(pose["yaw"] / 2); sample.pose.pose.orientation.w = math.cos(pose["yaw"] / 2)
                odom.publish(sample); next_odom = now + 0.05
            rclpy.spin_once(node, timeout_sec=0.005)
            if until():
                return True
        return False

    def call(client, request, publish_odom=True):
        future = client.call_async(request)
        assert spin(3, future.done, publish_odom), "service deadline"
        return future.result()

    def edit(operation, request_id, waypoint_id="", x=0.0, y=0.0, owner="alice", session="", clear=True, ids=()):
        request = ManageFusionWaypointQueue.Request()
        request.owner_id = owner; request.request_id = request_id; request.map_session_id = session
        request.operation = operation; request.clear_intermediates = clear; request.waypoint_id = waypoint_id
        request.x = float(x); request.y = float(y); request.has_yaw = False; request.ids = list(ids); request.reason = "test"
        return call(manage, request)

    def receipt(request_id):
        request = QueryNavigationGoal.Request(); request.goal_id = request_id
        return json.loads(call(query, request).result_json)

    def latest():
        return adapter[-1]

    def bridge_state(**extra):
        payload = dict(manual_latched=False, remote_active=False, sdk_paused=False, fusion_mode=True, ready=True, **extra)
        bridge.publish(String(data=json.dumps(payload)))

    def close(value, expected):
        return abs(value - expected) < 1e-6

    result = {"domain": 228, "sdk": False, "physical_robot": False, "store": str(store)}
    try:
        first = start()
        assert manage.wait_for_service(timeout_sec=10)
        assert spin(3, lambda: adapter and goals)
        session_a = latest()["map_session_id"]
        assert not latest()["restore_pending"] and not latest()["restored"]
        assert edit(2, "req-final", "final", 4.0, 0.0).accepted
        assert edit(1, "req-mid", "mid", 2.0, 1.0).accepted
        assert spin(2, lambda: goals[-1].active and goals[-1].waypoint_id == "mid")
        assert spin(2, lambda: latest()["waypoint_queue"]["final_goal"]["relative"] is not None and
                    close(latest()["waypoint_queue"]["final_goal"]["relative"]["dx"], 3.0)), "relative offsets missing"
        mid = latest()["waypoint_queue"]["intermediates"][0]["relative"]
        assert close(mid["dx"], 1.0) and close(mid["dy"], 1.0) and close(mid["distance_m"], math.sqrt(2))
        checks.append("relative offsets of every queued point follow the robot pose")
        spin(0.5)
        saved = json.loads(store.read_text(encoding="utf-8"))
        assert saved["session"] == session_a and saved["final"]["id"] == "final" and len(saved["intermediates"]) == 1
        assert saved["last_pose"]["valid"] and close(saved["last_pose"]["x"], 1.0)
        checks.append("queue, offsets, pose and receipts are persisted")

        # The whole group restarts on a fault: kill the node, keep the file, start again.
        stop(first); goals.clear(); adapter.clear()
        second = start()
        assert manage.wait_for_service(timeout_sec=10)
        assert spin(3, lambda: adapter and latest()["map_session_id"] != session_a, publish_odom=False)
        session_b = latest()["map_session_id"]
        assert latest()["restore_pending"] and not latest()["restored"]
        assert spin(0.3, publish_odom=False) is False
        assert not goals or not goals[-1].active, "restore published a goal before any pose"
        # The new map starts wherever the robot stands; use a visibly different anchor.
        pose.update(x=10.0, y=10.0, yaw=math.pi / 2)
        assert spin(3, lambda: latest()["restored"] and goals and goals[-1].active and goals[-1].waypoint_id == "mid"), \
            "persisted route did not continue after the first pose"
        assert close(goals[-1].pose.position.x, 9.0) and close(goals[-1].pose.position.y, 11.0), goals[-1].pose
        final = latest()["waypoint_queue"]["final_goal"]
        assert close(final["x"], 10.0) and close(final["y"], 13.0), final
        assert latest()["restore_count"] == 1 and latest()["restored_from_session"] == session_a
        assert latest()["session_lineage"]["previous_session"] == session_a
        moved = receipt("req-mid")
        assert moved["found"] and moved["status"] == "accepted" and close(moved["x"], 9.0) and moved["restored_from_session"] == session_a
        assert receipt("req-final")["status"] == "queued"
        assert not latest()["restore_pending"]
        checks.append("restart re-anchors the persisted route at the first new pose, continues and keeps receipts")

        appended = edit(5, "req-append", "later", 4.0, 2.0, session=session_a)
        body = json.loads(appended.result_json)
        assert appended.accepted and body["coordinates_transformed_from"] == session_a, appended.result_json
        assert close(body["x"], 8.0) and close(body["y"], 13.0), body
        unknown = edit(1, "req-unknown", "nowhere", 1.0, 1.0, session="never-seen")
        assert not unknown.accepted and json.loads(unknown.result_json)["error"] == "map_session_unknown"
        current = edit(1, "req-current", "here", 11.0, 11.0, session=session_b)
        assert current.accepted and close(json.loads(current.result_json)["x"], 11.0)
        checks.append("previous-session coordinates are transformed, current used as-is, unknown rejected")

        request = ManualStepService.Request()
        request.owner_id = "alice"; request.request_id = "step-1"; request.reason = "test"
        segment = ManualSegment(); segment.lx = 0.0; segment.ly = 0.5; segment.rx = 0.0; segment.duration_s = 1.0
        request.segments = [segment]
        response = call(step, request)
        assert not response.accepted and json.loads(response.result_json)["error"] == "sdk_bridge_unavailable"
        bridge_state(); spin(0.3)
        request.request_id = "step-2"
        response = call(step, request); body = json.loads(response.result_json)
        assert response.accepted and body["status"] == "executing" and body["kind"] == "manual_step", response.result_json
        assert spin(2, lambda: steps and steps[-1].request_id == "step-2" and not steps[-1].cancel and close(steps[-1].segments[0].ly, 0.5))
        assert json.loads(call(step, request).result_json)["status"] == "executing" and len(steps) == 1
        generation = goals[-1].generation
        bridge_state(manual_step=dict(request_id="step-2", active=False, remaining_s=0, reason="duration_elapsed"))
        assert spin(2, lambda: goals[-1].generation > generation and goals[-1].active and goals[-1].waypoint_id == "mid"), \
            "finished step did not renew the active goal for a replan"
        assert receipt("step-2")["status"] == "finished"
        assert latest()["manual_step"]["request_id"] == "step-2" and not latest()["manual_step"]["active"]
        checks.append("manual step needs the actuator bridge, publishes once, replays idempotently and replans when it ends")

        request.request_id = "step-3"
        assert call(step, request).accepted
        stop_request = CancelNavigationGoal.Request(); stop_request.owner_id = "alice"; stop_request.goal_id = ""; stop_request.reason = "stop"
        response = call(cancel, stop_request); body = json.loads(response.result_json)
        assert response.cancelled and body["manual_step_cancelled"], response.result_json
        assert spin(2, lambda: steps[-1].cancel and steps[-1].request_id == "step-3")
        assert spin(2, lambda: not goals[-1].active and not latest()["waypoint_queue"]["has_final"])
        assert receipt("step-3")["status"] == "cancelled"
        spin(0.5)
        saved = json.loads(store.read_text(encoding="utf-8"))
        assert saved["final"] is None and not saved["intermediates"] and saved["previous_session"] == session_a
        checks.append("owner stop cancels the running step and the route, and persists the empty route")

        stop(second); goals.clear(); adapter.clear()
        saved["saved_wall_ns"] -= 60_000_000_000
        saved["final"] = {"id": "old", "x": 1.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "has_yaw": False,
                          "rel": {"dx": 1.0, "dy": 0.0, "dyaw": 0.0, "distance_m": 1.0}}
        store.write_text(json.dumps(saved), encoding="utf-8")
        third = start()
        assert manage.wait_for_service(timeout_sec=10)
        pose.update(x=0.0, y=0.0, yaw=0.0)
        assert spin(3, lambda: adapter and not latest()["restore_pending"])
        spin(0.5)
        assert not goals[-1].active and not latest()["restored"], "a stale persisted route was restored"
        assert json.loads(store.read_text(encoding="utf-8"))["final"] is None
        checks.append("a persisted route older than restore_max_age_s is discarded")
        stop(third)
        result.update(passed=True, checks=checks)
    except Exception as error:
        result.update(passed=False, failure=str(error), checks=checks)
        raise
    finally:
        for process in children:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in children:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL); process.wait()
        result["child_logs"] = []
        for log in logs:
            log.seek(0); result["child_logs"].append(log.read()[-2000:]); log.close()
        target = Path(os.environ.get("QUEUE_RESTORE_TEST_OUTPUT", "/tmp/queue_restore_ros_result.json"))
        target.write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(json.dumps(result, indent=2))
        node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
