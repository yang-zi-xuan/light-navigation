from __future__ import annotations
from concurrent.futures import ThreadPoolExecutor
import json
import os
import threading
import time
import uuid
import zmq
from .config import Settings
from .decision_journal import safe_emit
from .pocket3_control import Pocket3Controller
from .pocket4_control import Pocket4Controller
from .ros_subscribers import RosSensorNode, ROS_AVAILABLE, SingleThreadedExecutor, rclpy

ENDPOINT = os.getenv("VLN_SENSOR_BRIDGE_ENDPOINT", "ipc:///tmp/longan_codex_bridge.sock")

MOTION_WRITES = frozenset({"lightnav_navigate", "lightnav_stop"})
CACHE_READS = frozenset({
    "snapshot", "realsense_color", "phone_image", "phone_image_hd",
    "pocket3_image", "pocket3_image_hd", "pocket3_state",
    "pocket4_image", "pocket4_image_hd", "pocket4_state",
})
CACHE_READ_OPS = frozenset({"capabilities", "lightnav_status", "archive_information"})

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


def _wrap_deg(angle):
    return (angle + 180.0) % 360.0 - 180.0


def with_robot_pose(frame, navigation, pocket3=None, host_video_ingest=False):
    """Attach the robot pose corresponding to the image timestamp."""
    stamp = frame.get("stamp_ns") if isinstance(frame, dict) else None
    if not frame.get("ok") or isinstance(stamp, bool) or not isinstance(stamp, int) or stamp <= 0:
        return frame  # Nothing to locate without a capture time.
    if host_video_ingest:
        frame["stamp_basis"] = "host_video_ingest"
    if navigation is None:
        pose = {"available": False, "reason": "lightnav_unavailable"}
    else:
        try:
            pose = navigation.pose_at(stamp)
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


def dispatch_request(request, node, navigation, pocket3, cfg):
    if request == "snapshot":
        response = node.snapshot()
        response["sensors"]["pocket3_state"] = pocket3.state()
        return response
    if request == "realsense_color":
        return node.color_frame()
    if request == "phone_image":
        frame = with_robot_pose(node.phone_frame(), navigation, host_video_ingest=True)
        return navigation.bind_frame(frame) if navigation is not None else frame
    if request == "phone_image_hd":
        return with_robot_pose(node.phone_hd_frame(), navigation, host_video_ingest=True)
    if request == "pocket3_image":
        return with_robot_pose(node.pocket3_frame(), navigation, pocket3)
    if request == "pocket3_image_hd":
        return with_robot_pose(node.pocket3_hd_frame(), navigation, pocket3)
    if request == "pocket3_state":
        return pocket3.state()
    if request in ("pocket4_image", "pocket4_image_hd"):
        frame = node.pocket4_frame() if request == "pocket4_image" else node.pocket4_hd_frame()
        frame = with_robot_pose(frame, navigation, host_video_ingest=True)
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
    if request.startswith("{"):
        try:
            payload = json.loads(request)
        except json.JSONDecodeError:
            payload = {}
        op = payload.get("op") if isinstance(payload, dict) else None
        if op == "capabilities":
            return {"ok": True, "protocol_version": 3, "motion_backend": "lightnav",
                    "information_archive": getattr(node, "information_archive", None) is not None,
                    "decision_journal": journal_status(node)}
        if op in {"lightnav_status", "lightnav_navigate", "lightnav_query", "lightnav_stop"}:
            return navigation.request(payload) if navigation else {"ok": False, "error": "lightnav_unavailable"}
        if op == "archive_information":
            archive = getattr(node, "information_archive", None)
            if archive is None:
                description = {"status": "error", "error": "information_archive_unavailable"}
                if getattr(node, "information_archive_error", None):
                    description["exception"] = node.information_archive_error
            else:
                try:
                    description = archive.enqueue(payload)
                except Exception as exc:
                    description = {"status": "error", "error": "information_archive_enqueue_failed",
                                   "exception": type(exc).__name__}
            return {"ok": description.get("status") in {"queued", "saved", "skipped"},
                    "information_archive": description}
    return {"ok": False, "error": "unknown request"}


def encode_response(request, node, navigation, pocket3, cfg, received_ns=None):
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
        response = dispatch_request(request, node, navigation, pocket3, cfg)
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


def serve_requests(socket, executor_thread, node, navigation, pocket3, cfg, ros_ok):
    # ROS caches return locked snapshots. Keep all service calls (including
    # queries) and writes in one FIFO lane; no new rclpy Client concurrency.
    readers = ThreadPoolExecutor(max_workers=4, thread_name_prefix="bridge-read")
    commands = ThreadPoolExecutor(max_workers=1, thread_name_prefix="bridge-command")
    pending = {}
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
            if socket.poll(20 if pending else 250, zmq.POLLIN):
                frames = socket.recv_multipart()
                received_ns = time.monotonic_ns()
                request = frames[-1]
                pool = readers if is_cache_read(request) else commands
                future = pool.submit(encode_response, request, node, navigation, pocket3, cfg, received_ns)
                # Preserve the REQ identity/delimiter (and optional request ID).
                # Only this thread touches the ZeroMQ socket.
                pending[future] = frames[:-1]
    finally:
        for future in pending:
            future.cancel()
        readers.shutdown(wait=True)
        commands.shutdown(wait=True)


def main():
    if not ROS_AVAILABLE:
        raise SystemExit("ROS2 Python modules not found. Run this with hiking_deploy_g1/setup_g1_foxy.sh sourced.")
    cfg = Settings()
    if cfg.motion_backend != "lightnav":
        raise SystemExit("VLN_MOTION_BACKEND must be lightnav")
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
        navigation_observation_only=True,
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
    from .lightnav_ros import LightNavRosBridge
    navigation = LightNavRosBridge(node)
    node.lightnav_frame = navigation.add_frame
    pocket3 = Pocket3Controller(node, cfg)
    node.pocket4 = Pocket4Controller(node, cfg)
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
        serve_requests(socket, spin_thread, node, navigation, pocket3, cfg, rclpy.ok)
    except KeyboardInterrupt:
        pass
    finally:
        navigation.close()
        socket.close(0)
        if node.information_archive is not None:
            node.information_archive.close()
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
