"""Isolated localhost ROS acceptance. Starts no sensors, SDK or physical robot.

Run after sourcing the newly built workspace with ROS_DOMAIN_ID=229 and
ROS_LOCALHOST_ONLY=1. Synthetic odometry/MINCO never leave this local domain.
"""
import json
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Odometry
from plan_interfaces.msg import (NavigationGoal, NavigationProgress, NavigationQueueState,
                                 MincoTrajectory, CmdVelOri, RelativeGoal, RelativeGoalResult)
from plan_interfaces.srv import ManageWaypointQueue, PreviewNavigationSegment
from point_lio_enhance.msg import LioInfo
from sdf_interfaces.msg import SdfMap
from ament_index_python.packages import get_package_prefix, get_package_share_directory


def main():
    assert os.environ.get("ROS_DOMAIN_ID") == "229", "Requires isolated ROS_DOMAIN_ID=229"
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1", "Requires localhost-only discovery"
    rclpy.init()
    node = rclpy.create_node("waypoint_queue_acceptance")
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    commands, goals, states, trajectories, relative = [], [], [], [], []
    node.create_subscription(NavigationGoal, "/g1/navigation/active_goal", goals.append, latched)
    node.create_subscription(NavigationQueueState, "/g1/navigation/queue_state", states.append, latched)
    node.create_subscription(CmdVelOri, "/g1/cmd_vel_ori", commands.append, 10)
    node.create_subscription(MincoTrajectory, "/minco_trajectory", trajectories.append, 10)
    node.create_subscription(RelativeGoalResult, "/g1/relative_goal/result", relative.append, 10)
    odom = node.create_publisher(Odometry, "/Odometry_to_base_link", qos_profile_sensor_data)
    traj = node.create_publisher(MincoTrajectory, "/minco_trajectory", 10)
    direct = node.create_publisher(PoseStamped, "/g1/goal_pose", 10)
    rel = node.create_publisher(RelativeGoal, "/g1/relative_goal", 10)
    injected = node.create_publisher(NavigationGoal, "/g1/navigation/active_goal", latched)
    maps = node.create_publisher(SdfMap, "/sdf_map", latched)
    lio = node.create_publisher(LioInfo, "/point_lio_enhance/lio_info", qos_profile_sensor_data)
    service = node.create_client(ManageWaypointQueue, "/g1/navigation/queue")
    preview = node.create_client(PreviewNavigationSegment, "/g1/navigation/preview_segment")
    children, logs = [], []
    checks = []
    position = 0.0
    last_odom_stamp = None

    def start(package, executable, args=()):
        log = tempfile.TemporaryFile(mode="w+"); logs.append(log)
        path = str(Path(get_package_prefix(package)) / "lib" / package / executable)
        process = subprocess.Popen([path, *args], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        children.append(process)
        return process

    def spin(seconds=0.2, until=lambda: False, publish_odom=True):
        nonlocal last_odom_stamp
        deadline = time.monotonic() + seconds
        next_odom = 0.0
        while time.monotonic() < deadline:
            for process in children:
                assert process.poll() is None, "Isolated child exited"
            now = time.monotonic()
            if publish_odom and now >= next_odom:
                sample = Odometry(); sample.header.frame_id = "map"; sample.child_frame_id = "g1_base_link"
                sample.header.stamp = node.get_clock().now().to_msg(); last_odom_stamp = sample.header.stamp
                sample.pose.pose.position.x = position; sample.pose.pose.orientation.w = 1.0
                odom.publish(sample); next_odom = now + 0.02
            rclpy.spin_once(node, timeout_sec=0.005)
            if until(): return True
        return False

    def manage(operation, id="", x=0.0, ids=(), publish_odom=True, clear_intermediates=True):
        request = ManageWaypointQueue.Request(); request.operation = operation
        request.clear_intermediates = clear_intermediates
        request.waypoint.id = id; request.waypoint.pose.header.frame_id = "map"
        request.waypoint.pose.pose.position.x = float(x); request.waypoint.pose.pose.orientation.w = 1.0
        request.ids = list(ids)
        future = service.call_async(request)
        assert spin(3, future.done, publish_odom), "queue service deadline"
        return future.result()

    def minco(goal, endpoint):
        msg = MincoTrajectory(); msg.header.frame_id = "map"; msg.header.stamp = node.get_clock().now().to_msg()
        msg.navigation_session = goal.session_id; msg.navigation_generation = goal.generation
        msg.head_position = [position, 0.0, 0.0]; msg.tail_position = [float(endpoint), 0.0, 0.0]
        msg.piece_n = 1; msg.times = [3.0]; traj.publish(msg)
        return msg

    result = {"domain": 229, "sdk": False, "physical_robot": False}
    try:
        assert ManageWaypointQueue.Request().clear_intermediates is True, "service clearing default changed"
        start("navigation_bridge", "waypoint_queue")
        start("mpc_tracking", "forward_path_tracking", ["--ros-args", "-p", "queue.enabled:=true"])
        start("navigation_bridge", "relative_goal_bridge", ["--ros-args", "-p", "relative_goal.output_observation_stamp:=true"])
        assert service.wait_for_service(timeout_sec=10)
        assert spin(5, lambda: goals and states and traj.get_subscription_count() > 0 and direct.get_subscription_count() > 0)
        assert all(not value.active for value in goals), "empty startup issued an active goal"
        for index in range(4): assert manage(1, "p" + str(index), index + 1).accepted
        overflow = manage(1, "overflow", 8)
        assert not overflow.accepted and not overflow.state.active_id
        assert manage(2, "final", 5).accepted
        assert spin(2, lambda: goals[-1].active and goals[-1].waypoint_id == "final")
        assert not states[-1].intermediates, "setting a new final retained old staged intermediates"
        for index in range(4): assert manage(1, "p" + str(index), index + 1).accepted
        assert spin(2, lambda: goals[-1].active and goals[-1].waypoint_id == "p0")
        old_goal = goals[-1]
        minco(old_goal, 1)
        assert spin(2, lambda: commands and commands[-1].v_x > 0), "matching MINCO did not track"
        position = 1.0
        assert spin(3, lambda: goals[-1].waypoint_id == "p1"), "typed arrival did not advance"
        assert spin(2, lambda: states[-1].generation == goals[-1].generation and
                    [p.id for p in states[-1].intermediates] == ["p1", "p2", "p3"]), "queue state did not reflect consumed intermediate"
        assert manage(3, ids=["p1"]).accepted
        assert spin(2, lambda: goals[-1].waypoint_id == "p2")
        invalid_remove = manage(3, ids=["p2", "missing"])
        assert not invalid_remove.accepted and invalid_remove.state.active_id == "p2"
        checks.append("4 intermediate capacity, independent final, typed arrival removes visited item, atomic active deletion")
        active_generation = goals[-1].generation
        preserved = manage(2, "updated_final", 6, clear_intermediates=False)
        assert preserved.accepted and preserved.state.active_id == "p2"
        assert preserved.state.generation == active_generation
        assert [p.id for p in preserved.state.intermediates] == ["p2", "p3"]
        assert preserved.state.final_goal.id == "updated_final"
        spin(0.1)
        assert goals[-1].waypoint_id == "p2" and goals[-1].generation == active_generation
        conflict = manage(2, "p3", 7, clear_intermediates=False)
        assert not conflict.accepted and conflict.state.final_goal.id == "updated_final"
        assert conflict.state.generation == active_generation
        checks.append("preserving intermediates updates final without republishing active identity; conflicting final ID rejected atomically")
        cancelled_generation = goals[-1].generation
        delayed_direct = PoseStamped(); delayed_direct.header.frame_id = "map"
        delayed_direct.header.stamp = (node.get_clock().now() + Duration(nanoseconds=40000000)).to_msg()
        delayed_direct.pose.position.x = 1.0; delayed_direct.pose.orientation.w = 1.0
        assert manage(4).accepted
        direct.publish(delayed_direct)
        assert spin(2, lambda: not goals[-1].active and goals[-1].generation > cancelled_generation)
        spin(0.2); commands.clear()
        minco(old_goal, 1); spin(0.5)
        assert commands and all(m.v_x == 0 and m.v_yaw == 0 for m in commands), "old trajectory resumed after clear"
        assert not goals[-1].active
        bad = PoseStamped(); bad.header.frame_id="map";bad.header.stamp.sec=-1;bad.pose.orientation.w=1.0
        direct.publish(bad);spin(0.1)
        bad.header.stamp.sec=1;bad.header.stamp.nanosec=1000000000;direct.publish(bad);spin(0.1)
        assert manage(4).accepted, "invalid direct timestamp terminated queue"
        checks.append("clear cancels accepted path and delayed old MINCO or 40ms-future old direct remain inactive; invalid timestamp rejected")
        assert manage(1, "staged_a", 2).accepted and manage(1, "staged_b", 3).accepted
        staged = manage(2, "staged_final", 4, clear_intermediates=False)
        assert staged.accepted and staged.state.active_id == "staged_a"
        assert [p.id for p in staged.state.intermediates] == ["staged_a", "staged_b"]
        assert manage(3, ids=["staged_a", "staged_b"]).accepted
        assert spin(2, lambda: goals[-1].waypoint_id == "staged_final")
        final_generation = goals[-1].generation
        assert manage(2, "staged_final", 4, clear_intermediates=False).accepted
        assert spin(2, lambda: goals[-1].generation > final_generation)
        assert manage(4).accepted
        checks.append("preserve choice starts staged intermediates; with no remaining intermediate a new final still changes execution identity")
        position = 0.0
        assert manage(2, "append_a", 2).accepted
        assert spin(2, lambda: goals[-1].active and goals[-1].waypoint_id == "append_a")
        append_goal = goals[-1]
        minco(append_goal, 2)
        assert spin(2, lambda: commands and commands[-1].v_x > 0), "append fixture did not track"
        spin(0.1)
        goal_count = len(goals)
        commands.clear()
        appended = manage(ManageWaypointQueue.Request.APPEND_FINAL, "append_b", 4)
        assert appended.accepted and appended.reason == "final_appended"
        assert appended.state.active_id == "append_a" and appended.state.generation == append_goal.generation
        assert [p.id for p in appended.state.intermediates] == ["append_a"]
        assert appended.state.final_goal.id == "append_b"
        spin(0.2)
        assert len(goals) == goal_count, "append republished or cancelled the retained active goal"
        assert commands and all(m.v_x > 0 for m in commands), "append interrupted the existing trajectory"
        duplicate = manage(ManageWaypointQueue.Request.APPEND_FINAL, "append_a", 6)
        assert not duplicate.accepted and duplicate.state.revision == appended.state.revision
        assert duplicate.state.generation == append_goal.generation and duplicate.state.final_goal.id == "append_b"
        position = 2.0
        assert spin(3, lambda: goals[-1].waypoint_id == "append_b"), "promoted final did not advance to appended final"
        assert goals[-1].generation > append_goal.generation
        minco(goals[-1], 4)
        assert spin(2, lambda: commands[-1].v_x > 0)
        position = 4.0
        assert spin(3, lambda: states[-1].completed and not goals[-1].active), "appended final did not complete"
        completed_generation = states[-1].generation
        after_completion = manage(ManageWaypointQueue.Request.APPEND_FINAL, "append_b", 6)
        assert after_completion.accepted and not after_completion.state.intermediates
        assert after_completion.state.active_id == "append_b" and after_completion.state.generation > completed_generation
        checks.append("atomic append promotes unfinished final, preserves command identity and tracking, then advances and permits completed ID reuse")
        assert manage(2, "capacity_final", 8).accepted
        for index in range(4):
            full = manage(1, "capacity_p" + str(index), index + 1)
            assert full.accepted
        assert spin(2, lambda: goals[-1].waypoint_id == "capacity_p0")
        full_state = full.state
        full_goal_count = len(goals)
        overflow = manage(ManageWaypointQueue.Request.APPEND_FINAL, "overflow_final", 9)
        assert not overflow.accepted and overflow.reason == "intermediate_capacity"
        assert overflow.state.revision == full_state.revision and overflow.state.generation == full_state.generation
        assert [p.id for p in overflow.state.intermediates] == ["capacity_p" + str(i) for i in range(4)]
        assert overflow.state.final_goal.id == "capacity_final"
        spin(0.1)
        assert len(goals) == full_goal_count, "rejected append changed active command"
        assert manage(4).accepted
        assert manage(1, "append_staged_a", 1).accepted and manage(1, "append_staged_b", 2).accepted
        staged_append = manage(ManageWaypointQueue.Request.APPEND_FINAL, "append_staged_final", 3)
        assert staged_append.accepted and staged_append.state.active_id == "append_staged_a"
        assert [p.id for p in staged_append.state.intermediates] == ["append_staged_a", "append_staged_b"]
        assert manage(4).accepted
        checks.append("append capacity rejection leaves route untouched; append without an old final starts staged intermediates in order")
        position = 0.0
        spin(0.1)  # CLEAR_ALL conservatively fences external stamps for 50 ms.
        pose = PoseStamped(); pose.header.frame_id = "map"; pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.position.x = 2.0; pose.pose.orientation.w = 1.0; direct.publish(pose)
        assert spin(2, lambda: goals[-1].active and goals[-1].waypoint_id == "direct")
        minco(goals[-1], 2)
        assert spin(2, lambda: commands[-1].v_x > 0)
        spin(0.3)
        request = RelativeGoal(); request.header.frame_id = "g1_base_link"; request.header.stamp = last_odom_stamp
        request.request_id = "queue_relative_isolated"; request.x = 3.0; rel.publish(request)
        assert spin(3, lambda: relative and relative[-1].accepted and goals[-1].pose.position.x > 2.9)
        checks.append("direct and observation-time relative goal both pass through sole queue owner")
        # Stop samples while continuing callbacks. This new observation is
        # newer than the entire odometry history, so resolution must wait.
        spin(0.05, publish_odom=False)
        pending = RelativeGoal(); pending.header.frame_id = "g1_base_link"
        pending.header.stamp = node.get_clock().now().to_msg()
        pending.request_id = "queue_relative_pending_before_clear"; pending.x = 4.0
        rel.publish(pending)
        spin(0.03, publish_odom=False)
        assert not any(value.request_id == pending.request_id for value in relative), "relative request did not remain pending"
        cleared = manage(4, publish_odom=False)
        assert cleared.accepted
        assert spin(0.15, lambda: any(value.request_id == pending.request_id for value in relative))
        resolved = next(value for value in relative if value.request_id == pending.request_id)
        assert resolved.accepted, resolved.reason
        assert resolved.goal.header.stamp == pending.header.stamp, "classic relative output lost observation stamp"
        spin(0.1)
        assert not goals[-1].active and goals[-1].generation == cleared.state.generation
        assert spin(2, lambda: states[-1].generation == cleared.state.generation and not states[-1].active_id), "pending relative request revived a cleared queue"
        checks.append("relative pending before clear resolves after odometry resumes yet observation-stamp fence keeps queue inactive")
        # A delayed command from the old session cannot undo a new-session cancel.
        newer = NavigationGoal(); newer.header.frame_id = "map"; newer.header.stamp = node.get_clock().now().to_msg()
        newer.session_id = "isolated_new_session"; newer.generation = 1; newer.active = False; injected.publish(newer)
        spin(0.2); commands.clear(); injected.publish(old_goal); minco(old_goal, 1); spin(0.5)
        assert commands and all(m.v_x == 0 and m.v_yaw == 0 for m in commands)
        checks.append("new-session cancel fences delayed old-session active command and trajectory")
        # This fault-injection writer retains old_goal as TRANSIENT_LOCAL state.
        # Remove it before a later planner joins; only the real queue may own
        # the preview scenario's active_goal history.
        node.destroy_publisher(injected)
        # A seeded LIO recovery (recovery_count change) drops the goal made for the old pose.
        def lio_info(count):
            info = LioInfo(); info.tracking_valid = True; info.recovery_count = count; lio.publish(info)
        assert spin(3, lambda: lio.get_subscription_count() > 0)
        lio_info(0); spin(0.3)  # first sample is only the baseline
        assert manage(2, "recovery_final", 2).accepted
        assert spin(2, lambda: goals[-1].active and goals[-1].waypoint_id == "recovery_final")
        recovery_goal = goals[-1]
        lio_info(0); spin(0.3)
        assert goals[-1].active, "unchanged recovery_count cleared the queue"
        lio_info(1)
        assert spin(2, lambda: not goals[-1].active and goals[-1].generation > recovery_goal.generation), "LIO recovery kept the old goal"
        assert spin(2, lambda: not states[-1].active_id and not states[-1].has_final and states[-1].reason == "lio_recovery")
        spin(0.2); commands.clear(); minco(recovery_goal, 2); spin(0.5)
        assert commands and all(m.v_x == 0 and m.v_yaw == 0 for m in commands), "old trajectory resumed after LIO recovery"
        checks.append("LIO recovery_count change clears queue and active goal; unchanged count and first sample do not")
        # Preview uses the real planner with no active command. It may return a
        # JPS route but must never issue MINCO or alter the queue.
        planner_config = str(Path(get_package_share_directory("g1_navigation_bringup")) / "config/gcopter_param.yaml")
        start("gcopter", "global_planning", ["--ros-args", "--params-file", planner_config,
                                             "-p", "queue.enabled:=true", "-p", "log.enable:=false"])
        assert preview.wait_for_service(timeout_sec=10)
        # Observer, tracker and the newly started planner must all be matched
        # before explicitly publishing this scenario's inactive generation.
        assert spin(3, lambda: node.count_subscribers("/g1/navigation/active_goal") >= 3)
        preview_clear = manage(4)
        assert preview_clear.accepted
        assert spin(2, lambda: not goals[-1].active and
                    goals[-1].generation == preview_clear.state.generation and
                    states[-1].generation == preview_clear.state.generation and
                    not states[-1].active_id and not states[-1].has_final), "preview queue is not inactive"
        grid = SdfMap(); grid.initialize = True; grid.header.frame_id = "map"
        grid.header.stamp = node.get_clock().now().to_msg(); grid.revision = 7
        grid.map_size.x = grid.map_size.y = 100; grid.origin.x = grid.origin.y = -5.0
        grid.scale = 0.1; grid.sdf = [5.0] * 10000
        assert spin(3, lambda: maps.get_subscription_count() > 0)
        maps.publish(grid); spin(0.5)
        count = len(trajectories)
        result["preview_baseline_trajectory_count"] = count
        spin(0.3)
        assert len(trajectories) == count, "inactive planner published MINCO before preview request"
        request = PreviewNavigationSegment.Request(); request.start.x = 0.0; request.goal.x = 2.0
        future = preview.call_async(request)
        assert spin(5, future.done), "preview deadline"
        response = future.result(); assert response.accepted, response.reason
        assert response.preview.map_revision == 7 and response.preview.map_width == 100
        assert response.preview.resolution == 0.1 and response.preview.points
        spin(0.2); assert len(trajectories) == count, "preview published an executable trajectory"
        checks.append("real planner JPS preview retains map revision/geometry and publishes no MINCO")
        assert manage(2,"cache_final",3).accepted
        assert manage(1,"cache_p0",1).accepted and manage(1,"cache_p1",2).accepted
        assert spin(8,lambda: states and len(states[-1].previews)==2), "adjacent previews did not populate bounded cache"
        assert all(p.map_revision==7 and p.map_width==100 for p in states[-1].previews)
        assert all(value.navigation_session and value.navigation_generation for value in trajectories[count:])
        checks.append("queue caches both adjacent JPS segments with map metadata while active MINCO retains command identity")
        assert manage(4).accepted
        spin(0.2)
        result.update(passed=True, checks=checks, command_samples=len(commands))
    except Exception as error:
        result.update(passed=False, failure=str(error), checks=checks)
        result["trajectory_tail"] = [dict(session=m.navigation_session, generation=m.navigation_generation,
            stamp_ns=m.header.stamp.sec*1000000000+m.header.stamp.nanosec,
            head=list(m.head_position), tail=list(m.tail_position)) for m in trajectories[-20:]]
        result["active_goal_tail"] = [dict(session=m.session_id, generation=m.generation,
            active=m.active, waypoint_id=m.waypoint_id,
            stamp_ns=m.header.stamp.sec*1000000000+m.header.stamp.nanosec) for m in goals[-10:]]
        raise
    finally:
        for process in children:
            if process.poll() is None: os.killpg(process.pid, signal.SIGINT)
        for process in children:
            try: process.wait(timeout=5)
            except subprocess.TimeoutExpired: os.killpg(process.pid, signal.SIGKILL); process.wait()
        result["child_logs"] = []
        for log in logs:
            log.seek(0); result["child_logs"].append(log.read()[-2000:]); log.close()
        target = Path(os.environ.get("QUEUE_TEST_OUTPUT", "/tmp/waypoint_queue_ros_result.json"))
        target.write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(json.dumps(result, indent=2))
        node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__": main()
