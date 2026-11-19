from __future__ import annotations
from concurrent.futures import ThreadPoolExecutor
import json
import os
import threading
import time
import uuid
import zmq
from .arm_control import ARM_OPS, ARM_STEP_OPS, ARM_WRITES, ArmOutletClient
from .arm_mode import ArmModeBridge
from .arm_submission import ArmSubmission
from .config import Settings
from .decision_journal import safe_emit
from .pocket3_control import Pocket3Controller
from .pocket4_control import Pocket4Controller
from .ros_subscribers import RosSensorNode, ROS_AVAILABLE, SingleThreadedExecutor, rclpy

ENDPOINT = os.getenv("VLN_SENSOR_BRIDGE_ENDPOINT", "ipc:///tmp/vln_sensor_bridge.sock")

MOTION_WRITES = frozenset({
    "set_lidar_goal", "manage_lidar_queue", "manage_lidar_queue_v2", "cancel_lidar_goal",
    "manual_step", "cancel_manual_step", "step", "direct_step", "direct_cancel", "stop",
}) | ARM_WRITES | {"arm_submit"}
CACHE_READS = frozenset({
    "snapshot", "realsense_color", "phone_image", "phone_image_hd", "pocket3_image",
    "pocket3_image_hd", "pocket3_state", "phone_gps", "phone_navigation",
    "pocket4_image", "pocket4_image_hd", "pocket4_state",
})
# Arm preparation uses a dedicated ROS client, independent of the serial route lane.
CACHE_READ_OPS = frozenset({"capabilities", "lidar_state", "observe_lidar", "status", "archive_information",
                            "arm_submission_query"}) | ARM_OPS


def journal_status(node):
    """Logging availability is diagnostic metadata, never a bridge failure."""
    try:
        journal = getattr(node, "decision_journal", None)
        if journal is not None:
            return {"available": True, **journal.status()}
        return {"available": False, "error": getattr(node, "decision_journal_error", None)}
    except Exception as exc:
        return {"available": False, "error": type(exc).__name__}


def _without_images(value):
    """Keep image references and metadata, without copying encoded pixels."""
    if not isinstance(value, dict):
        return value
    result = {key: item for key, item in value.items()
              if key not in {"image_base64", "jpeg_base64", "png_base64", "images"}}
    if any(key in value for key in ("image_base64", "jpeg_base64", "png_base64")):
        result["image_data_omitted"] = True
    if isinstance(value.get("images"), list):
        result["images"] = [
            {key: frame[key] for key in ("source", "image_index", "mime_type", "path", "status")
             if key in frame}
            for frame in value["images"][:8] if isinstance(frame, dict)]
    return result


def _log_rpc(journal, event, call_id, request, **fields):
    # The logger and all metadata preparation are outside the dispatch failure
    # boundary: even a broken recorder must not change or repeat an operation.
    if journal is None:
        return
    try:
        if isinstance(request, bytes):
            request = request.decode("utf-8", errors="replace")
        try:
            arguments = json.loads(request)
        except (ValueError, TypeError):
            arguments = request
        operation = arguments.get("op") if isinstance(arguments, dict) else request
        if "result" in fields:
            fields["result"] = _without_images(fields["result"])
        safe_emit(journal, event, call_id=call_id, operation=operation,
                  arguments=_without_images(arguments), **fields)
    except Exception:
        pass


def _with_full_map_sources(payload, lidar):
    """Attach source PNGs on the server; never send their base64 to the model.

    Only the exact observed snapshot, session, model pixels and geometry can
    supply an attachment. Client-provided source attachments are not trusted.
    """
    from .lidar_goal_archive import requires_full_source
    value = {key: item for key, item in payload.items() if key != "full_source_images"}
    frames = value.get("images")
    observations = value.get("result", {}).get("observations", []) if isinstance(value.get("result"), dict) else []
    if not isinstance(frames, list) or not isinstance(observations, list):
        return value
    attachments = []
    lookup = getattr(getattr(lidar, "archive", None), "snapshot_full_image", None)
    for frame in frames:
        if not isinstance(frame, dict) or frame.get("source") != "map_fused":
            continue
        index = frame.get("image_index")
        candidates = [item for item in observations if isinstance(item, dict)
                      and item.get("source") == "map_fused"
                      and isinstance(item.get("image_indices"), list) and index in item["image_indices"]]
        if len(candidates) != 1:
            # No complete modern observation identity means there is no safe
            # source to attach. Legacy observations keep their old contract.
            if any(isinstance(item, dict) and item.get("source") == "map_fused"
                   and requires_full_source(item.get("geometry")) for item in observations):
                attachments.append({"source": "map_fused", "image_index": index,
                                    "status": "error", "error": "full_source_observation_ambiguous"})
            continue
        observed = candidates[0]
        required = requires_full_source(observed.get("geometry"))
        full = None
        if callable(lookup):
            try:
                full = lookup(observed.get("snapshot_id"), observed.get("map_session_id"),
                              model_image=frame.get("data"), model_geometry=observed.get("geometry"))
            except Exception as exc:
                full = {"status": "error", "error": "full_source_lookup_failed", "exception": type(exc).__name__}
        if not isinstance(full, dict):
            full = {"status": "error", "error": "full_source_cache_unavailable"}
        if full.get("status") == "available" or required:
            attachments.append({"source": "map_fused", "image_index": index, **full})
    if attachments:
        value["full_source_images"] = attachments
    return value


def _wrap_deg(angle):
    return (angle + 180.0) % 360.0 - 180.0


def with_robot_pose(frame, lidar, pocket3=None, host_video_ingest=False):
    """Tag a camera frame with where the robot stood and which way it looked.

    Pictures give direction; distances come from the radar map, so a picture
    without its pose cannot be turned into a target. Phone frames look straight
    ahead; Pocket 3 frames carry the gimbal angles, and ``view_heading`` is the
    picture centre's bearing in the body frame and on the map.
    """
    stamp = frame.get("stamp_ns") if isinstance(frame, dict) else None
    if not frame.get("ok") or isinstance(stamp, bool) or not isinstance(stamp, int) or stamp <= 0:
        return frame  # Nothing to locate without a capture time.
    if host_video_ingest:
        frame["stamp_basis"] = "host_video_ingest"
    if lidar is None:
        pose = {"available": False, "reason": "lidar_backend_disabled"}
    else:
        try:
            pose = lidar.pose_at(stamp)
        except Exception as exc:
            pose = {"available": False, "reason": "pose_lookup_failed", "exception": type(exc).__name__}
    frame["robot_pose"] = pose
    pan = tilt = None
    if pocket3 is not None:
        try:
            state = pocket3.state()
        except Exception as exc:
            state = {"ok": False, "error": type(exc).__name__}
        controls = state.get("controls") if isinstance(state.get("controls"), dict) else {}
        pan = (controls.get("pan_deg") or {}).get("value")
        tilt = (controls.get("tilt_deg") or {}).get("value")
        frame["gimbal"] = {"ok": bool(state.get("ok")), "pan_deg": pan, "tilt_deg": tilt,
                           "zoom_ratio": state.get("zoom_ratio"), "age_ms": state.get("age_ms")}
        if not isinstance(pan, (int, float)):
            return frame
    else:
        pan = 0.0
    heading = {"body_bearing_deg": round(-pan, 1)}
    if pose.get("available"):
        heading["map_yaw_deg"] = round(_wrap_deg(pose["yaw_deg"] - pan), 1)
    frame["view_heading"] = heading
    return frame


def dispatch_request(request, node, lidar, pocket3, cfg):
    if request == "snapshot":
        response = node.snapshot()
        response["sensors"]["pocket3_state"] = pocket3.state()
        return response
    if request == "realsense_color":
        return node.color_frame()
    if request == "phone_image":
        return with_robot_pose(node.phone_frame(), lidar, host_video_ingest=True)
    if request == "phone_image_hd":
        return with_robot_pose(node.phone_hd_frame(), lidar, host_video_ingest=True)
    if request == "pocket3_image":
        return with_robot_pose(node.pocket3_frame(), lidar, pocket3)
    if request == "pocket3_image_hd":
        return with_robot_pose(node.pocket3_hd_frame(), lidar, pocket3)
    if request == "pocket3_state":
        return pocket3.state()
    if request in ("pocket4_image", "pocket4_image_hd"):
        frame = node.pocket4_frame() if request == "pocket4_image" else node.pocket4_hd_frame()
        frame = with_robot_pose(frame, lidar, host_video_ingest=True)
        frame.pop("view_heading", None)  # Pocket 4 pan is relative to the body and left-positive.
        pocket4 = getattr(node, "pocket4", None)
        if pocket4 is not None:
            frame["gimbal"] = pocket4.state()
            state = frame["gimbal"]
            pan = state.get("pan_deg")
            if state.get("ok") and isinstance(pan, (float, int)):
                frame["view_heading"] = {"body_bearing_deg": pan}
                pose = frame.get("robot_pose") or {}
                if pose.get("available"):
                    frame["view_heading"]["map_yaw_deg"] = round(_wrap_deg(pose["yaw_deg"] + pan), 1)
        return frame
    if request == "pocket4_state":
        pocket4 = getattr(node, "pocket4", None)
        return pocket4.state() if pocket4 is not None else {"ok": False, "error": "pocket4_unavailable"}
    if request == "phone_gps":
        return node.gps_fix()
    if request == "phone_navigation":
        return node.phone_navigation()
    if request.startswith("{"):
        try:
            payload = json.loads(request)
        except json.JSONDecodeError:
            payload = {}
        op = payload.get("op") if isinstance(payload, dict) else None
        if op == "capabilities":
            return {"ok": True, "protocol_version": 2,
                    "motion_backend": cfg.motion_backend,
                    "lidar_goal_archive": getattr(lidar, "archive", None) is not None,
                    "information_archive": getattr(node, "information_archive", None) is not None,
                    "decision_journal": journal_status(node),
                    "direct_protocol": 1 if lidar is None else None,
                    "direct_duration_min_s": 0.1,
                    "direct_duration_max_s": 3600.0,
                    "manual_step": lidar is not None,
                    "arm": getattr(node, "arm", None) is not None,
                    "deferred_writes": getattr(lidar, "deferred", None) is not None}
        if op == "archive_information":
            archive = getattr(node, "information_archive", None)
            if archive is None:
                description = {"status": "error", "error": "information_archive_unavailable"}
                if getattr(node, "information_archive_error", None):
                    description["exception"] = node.information_archive_error
            else:
                try:
                    description = archive.enqueue(_with_full_map_sources(payload, lidar))
                except Exception as exc:
                    description = {"status": "error", "error": "information_archive_enqueue_failed",
                                   "exception": type(exc).__name__}
            return {"ok": description.get("status") in {"queued", "saved", "skipped"},
                    "information_archive": description}
        if op in {"lidar_state", "observe_lidar", "set_lidar_goal", "manage_lidar_queue", "manage_lidar_queue_v2",
                  "query_lidar_goal", "cancel_lidar_goal", "manual_step", "query_manual_step",
                  "cancel_manual_step"}:
            return lidar.request(payload) if lidar else {"ok": False, "error": "lidar_backend_disabled"}
        if op in {"arm_submit", "arm_submission_query"}:
            submission = getattr(node, "arm_submission", None)
            if submission is None:
                return {"ok": False, "error": "arm_dispatch_unavailable"}
            return submission.submit(payload) if op == "arm_submit" else submission.query(payload)
        if op in ARM_OPS:
            if "arm_worker_generation" in payload:
                submission = getattr(node, "arm_submission", None)
                if (submission is None or submission.closed or
                        submission.generation != payload["arm_worker_generation"]):
                    return {"ok": False, "accepted": False, "error": "stale_arm_worker", "dispatched": False}
            arm = getattr(node, "arm_mode", None)
            if arm is None and op in ARM_STEP_OPS:
                return {"ok": False, "accepted": False, "error": "arm_step_unavailable", "dispatched": False}
            arm = arm or getattr(node, "arm", None)
            if arm is None:
                return {"ok": False, "accepted": False, "error": "arm_outlet_unavailable", "dispatched": False}
            return arm.request(payload)
        if op == "pocket4_view":
            pocket4 = getattr(node, "pocket4", None)
            if pocket4 is None:
                return {"ok": False, "accepted": False, "error": "pocket4_unavailable", "outcome": "not_sent"}
            return pocket4.set_view({key: value for key, value in payload.items() if key != "op"})
        if op == "pocket3_control":
            return pocket3.set_control({key: value for key, value in payload.items() if key != "op"})
        if op == "step":
            return node.legacy_step(payload)
        if op in {"direct_step", "direct_query", "direct_cancel"}:
            return node.direct_request(payload)
        if op == "stop":
            return node.stop_vln()
        if op == "status":
            return node.vln_status()
    return {"ok": False, "error": "unknown request"}


def encode_response(request, node, lidar, pocket3, cfg, received_ns=None):
    """Dispatch once; a bad sample or handler must not break the RPC exchange."""
    journal = getattr(node, "decision_journal", None)
    call_id = uuid.uuid4().hex
    started_ns = time.monotonic_ns()
    queue_wait_ms = (round((started_ns - received_ns) / 1000000, 3)
                     if received_ns is not None else None)
    _log_rpc(journal, "rpc.started", call_id, request, queue_wait_ms=queue_wait_ms)
    handler_started_ns = time.monotonic_ns()
    try:
        if isinstance(request, bytes):
            request = request.decode("utf-8")
        response = dispatch_request(request, node, lidar, pocket3, cfg)
        encoded = json.dumps(response, separators=(",", ":"), allow_nan=False)
    except Exception as exc:
        response = {"ok": False, "error": "bridge_request_failed",
                    "exception": type(exc).__name__}
        try:
            payload = json.loads(request)
        except Exception:
            payload = None
        if (isinstance(payload, dict) and isinstance(payload.get("op"), str)
                and payload["op"] in MOTION_WRITES):
            # The handler may have dispatched before failing, or only its
            # reply encoding failed. Never report rejection or retry motion.
            response["command_outcome_unknown"] = True
        encoded = json.dumps(response, separators=(",", ":"), allow_nan=False)
    completed_ns = time.monotonic_ns()
    _log_rpc(journal, "rpc.completed", call_id, request, result=response,
             queue_wait_ms=queue_wait_ms,
             handler_ms=round((completed_ns - handler_started_ns) / 1000000, 3),
             elapsed_ms=round((completed_ns - (received_ns if received_ns is not None else started_ns)) / 1000000, 3))
    return encoded


def is_cache_read(request):
    """Only known cache reads may run alongside the serial ROS service lane."""
    try:
        text = request.decode("utf-8") if isinstance(request, bytes) else request
        if text in CACHE_READS:
            return True
        payload = json.loads(text)
        return (isinstance(payload, dict) and isinstance(payload.get("op"), str)
                and payload["op"] in CACHE_READ_OPS)
    except Exception:
        return False


def is_arm_cancel(request):
    try:
        payload = json.loads(request)
    except (TypeError, ValueError):
        return False
    return isinstance(payload, dict) and payload.get("op") in ("arm_cancel", "arm_step_cancel")


def serve_requests(socket, executor_thread, node, lidar, pocket3, cfg, ros_ok):
    # ROS caches return locked snapshots. Keep all service calls (including
    # queries) and writes in one FIFO lane; no new rclpy Client concurrency.
    readers = ThreadPoolExecutor(max_workers=4, thread_name_prefix="bridge-read")
    commands = ThreadPoolExecutor(max_workers=1, thread_name_prefix="bridge-command")
    arm_stops = ThreadPoolExecutor(max_workers=1, thread_name_prefix="bridge-arm-stop")
    arm_submissions = ThreadPoolExecutor(max_workers=1, thread_name_prefix="bridge-arm-submit")
    pending = {}
    replay = None
    last_replay = 0.0
    try:
        while ros_ok():
            if not executor_thread.is_alive():
                # A live IPC socket with a dead ROS executor cannot recover by
                # itself. Exit so the service manager can restart this bridge.
                raise RuntimeError("ros_executor_stopped")
            for future in list(pending):
                if future.done():
                    envelope = pending.pop(future)
                    response = future.result().encode("utf-8")
                    try:
                        socket.send_multipart(envelope + [response], zmq.NOBLOCK)
                    except zmq.Again:
                        # A timed-out/slow client must not block observations.
                        # Its motion outcome remains unknown; never redispatch.
                        pass
            # Writes held during a navigation restart replay on the same serial
            # command lane as live writes, so ordering with new requests holds.
            if replay is not None and replay.done():
                replay = None
            if (replay is None and lidar is not None and getattr(lidar, "has_deferred", None)
                    and lidar.has_deferred() and time.monotonic() - last_replay >= 0.5):
                last_replay = time.monotonic()
                replay = commands.submit(lidar.replay)
            if socket.poll(20 if pending else 250, zmq.POLLIN):
                frames = socket.recv_multipart()
                received_ns = time.monotonic_ns()
                request = frames[-1]
                try:
                    payload = json.loads(request)
                except (TypeError, ValueError):
                    payload = None
                if isinstance(payload, dict) and payload.get("op") == "arm_submit":
                    pool = arm_submissions
                else:
                    pool = arm_stops if is_arm_cancel(request) else readers if is_cache_read(request) else commands
                future = pool.submit(encode_response, request, node, lidar, pocket3, cfg, received_ns)
                # Preserve the REQ identity/delimiter (and optional request ID).
                # Only this thread touches the ZeroMQ socket.
                pending[future] = frames[:-1]
    finally:
        # Do not start queued writes after ROS failure or bridge shutdown.
        submission = getattr(node, "arm_submission", None)
        if submission is not None:
            submission.close()
        for future in pending:
            future.cancel()
        arm_mode = getattr(node, "arm_mode", None)
        if arm_mode is not None:
            arm_mode.cancel_transitions()
        arm_stops.shutdown(wait=True)
        arm_submissions.shutdown(wait=True)
        readers.shutdown(wait=True)
        commands.shutdown(wait=True)


def main():
    if not ROS_AVAILABLE:
        raise SystemExit("ROS2 Python modules not found. Run this with hiking_deploy_g1/setup_g1_foxy.sh sourced.")
    cfg = Settings()
    os.environ["ROS_DOMAIN_ID"] = cfg.ros_domain_id
    rclpy.init()
    node = RosSensorNode(
        cfg.livox_cloud_topic, cfg.livox_imu_topic, cfg.joystick_topic,
        cfg.realsense_color_topic, cfg.realsense_color_max_width, cfg.realsense_color_jpeg_quality,
        cfg.phone_image_topic, cfg.phone_image_freshness_ms, cfg.realsense_color_zmq_addr,
        phone_image_hd_topic=cfg.phone_image_hd_topic,
        phone_image_hd_max_width=cfg.phone_image_hd_max_width,
        phone_image_hd_jpeg_quality=cfg.phone_image_hd_jpeg_quality,
        phone_image_hd_freshness_ms=cfg.phone_image_hd_freshness_ms,
        phone_gps_topic=cfg.phone_gps_topic,
        phone_gps_freshness_ms=cfg.phone_gps_freshness_ms,
        phone_navigation_topic=cfg.phone_navigation_topic,
        phone_navigation_freshness_ms=cfg.phone_navigation_freshness_ms,
        pocket3_image_topic=cfg.pocket3_image_topic,
        pocket3_image_max_width=cfg.pocket3_image_max_width,
        pocket3_image_jpeg_quality=cfg.pocket3_image_jpeg_quality,
        pocket3_image_freshness_ms=cfg.pocket3_image_freshness_ms,
        pocket3_image_hd_topic=cfg.pocket3_image_hd_topic,
        pocket3_image_hd_max_width=cfg.pocket3_image_hd_max_width,
        pocket3_image_hd_jpeg_quality=cfg.pocket3_image_hd_jpeg_quality,
        pocket3_image_hd_freshness_ms=cfg.pocket3_image_hd_freshness_ms,
        pocket4_image_topic=cfg.pocket4_image_topic,
        pocket4_image_jpeg_quality=cfg.pocket4_image_jpeg_quality,
        pocket4_image_freshness_ms=cfg.pocket4_image_freshness_ms,
        pocket4_image_hd_topic=cfg.pocket4_image_hd_topic,
        pocket4_image_hd_jpeg_quality=cfg.pocket4_image_hd_jpeg_quality,
        pocket4_image_hd_freshness_ms=cfg.pocket4_image_hd_freshness_ms,
    )
    # Separate from the motion backend so direct-mode observations are also
    # archived. Initialization failure affects only archive metadata.
    node.information_archive = None
    node.information_archive_error = None
    try:
        from .information_archive import InformationArchive
        node.information_archive = InformationArchive()
    except Exception as exc:
        node.information_archive_error = type(exc).__name__
    node.decision_journal = None
    node.decision_journal_error = None
    try:
        from .decision_journal import DecisionJournal
        node.decision_journal = DecisionJournal("ros_bridge")
    except Exception as exc:
        node.decision_journal_error = type(exc).__name__
    safe_emit(node.decision_journal, "bridge.started", motion_backend=cfg.motion_backend)
    lidar = None
    if cfg.motion_backend == "lidar":
        from .lidar_ros import LidarRosBridge
        lidar = LidarRosBridge(node)
    pocket3 = Pocket3Controller(node, cfg)
    node.pocket4 = Pocket4Controller(node, cfg)
    # A socket client only: it works whether or not an arm outlet is running.
    node.arm = ArmOutletClient()
    node.arm_mode = ArmModeBridge(node.arm, lidar)
    node.arm_submission = ArmSubmission(ENDPOINT)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    context = zmq.Context.instance()
    socket = context.socket(zmq.ROUTER)
    socket.setsockopt(zmq.LINGER, 0)
    socket.bind(ENDPOINT)
    print("VLN ROS sensor bridge ready", flush=True)
    try:
        serve_requests(socket, spin_thread, node, lidar, pocket3, cfg, rclpy.ok)
    except KeyboardInterrupt:
        pass
    finally:
        node.arm_submission.close()
        node.arm_mode.release_on_shutdown("arm_shared_" + node.arm_submission.generation)
        socket.close(0)
        if lidar is not None:
            lidar.close()
        if node.information_archive is not None:
            node.information_archive.close()
        node.shutdown_gate()
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        rclpy.shutdown()
        safe_emit(node.decision_journal, "bridge.stopped")
        if node.decision_journal is not None:
            try:
                node.decision_journal.close()
            except Exception:
                pass

if __name__ == "__main__":
    main()
