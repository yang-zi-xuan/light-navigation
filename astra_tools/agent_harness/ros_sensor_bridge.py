from __future__ import annotations
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
import threading
import time
from typing import NamedTuple, Optional
import uuid
import zmq
from .config import RGB_FRAME_SOURCES, Settings, bridge_endpoint
from .decision_journal import safe_emit, safe_emit_with_images
from .lightnav_ros import image_capture_stamp
from .pocket3_control import Pocket3Controller
from .pocket4_control import Pocket4Controller
from .pocket_camera import active_pocket_camera
from .pocket_view import VIEW_FIELDS as GIMBAL_AXES
from .ros_subscribers import RosSensorNode, ROS_AVAILABLE, SingleThreadedExecutor, rclpy

ENDPOINT = bridge_endpoint()

MOTION_WRITES = frozenset({"lightnav_navigate", "lightnav_stop", "netnav_navigate", "netnav_turn"})
MOTION_OPS = MOTION_WRITES | {"lightnav_status", "lightnav_query"}
PREVIEW_OP = "netnav_preview"
GIMBAL_WRITE = "pocket_set_view"
LEGACY_GIMBAL_WRITE = "pocket4_set_view"
GIMBAL_WRITES = frozenset({GIMBAL_WRITE, LEGACY_GIMBAL_WRITE})
CAMERA_READS = frozenset(RGB_FRAME_SOURCES) | {"pocket3_state", "pocket4_state"}
CACHE_READS = CAMERA_READS | {"snapshot"}
CACHE_READ_OPS = frozenset({"capabilities", "lightnav_status", "archive_information"})
JSON_REQUEST_OPS = MOTION_OPS | CACHE_READ_OPS | CACHE_READS | GIMBAL_WRITES | {PREVIEW_OP}
LOGGED_OPS = MOTION_WRITES | CAMERA_READS | {"archive_information"} | GIMBAL_WRITES
TASK_LOGGED_OPS = LOGGED_OPS | {"lightnav_status", "lightnav_query", "snapshot"}
_TASK_FIELDS = ("task_id", "task_started_at_ns", "owner_id", "source", "call_id")
_MOTION_ARGUMENTS = {
    "lightnav_navigate": ("op", "owner_id", "instruction", "observation_token"),
    "lightnav_stop": ("op", "owner_id", "reason", "close_session"),
    "lightnav_query": ("op", "owner_id", "request_id"),
    "netnav_navigate": ("op", "owner_id", "instruction", "frame_id", "camera_source", "capture_stamp_ns"),
    "netnav_turn": ("op", "owner_id", "angle_deg"),
    **{operation: ("op", *GIMBAL_AXES) for operation in GIMBAL_WRITES},
}
_RESULT_FIELDS = ("ok", "error", "exception")
_ARCHIVE_ARGUMENT_FIELDS = ("observation_id", "task_id", "owner_id", "requested_ns", "returned_ns")
_ARCHIVE_RESULT_FIELDS = ("observation_id", "task_id", "status", "directory", "record_path", "error", "exception")
_IMAGE_FIELDS = ("source", "image_index", "mime_type")
_CAMERA_FIELDS = _RESULT_FIELDS + ("sensor", "device", "topic", "snapshot_id", "frame_id",
    "stamp_ns", "stamp_basis", "capture_stamp_ns", "receive_time_ns", "sequence", "age_ms", "source_age_ms",
    "width", "height", "jpeg_width", "jpeg_height", "encoding", "mime_type", "freshness_limit_ms",
    "fresh", "available", "connected", "valid", "pan_deg",
    "tilt_deg", "zoom_ratio", "observation_token", "navigation_observation_error")
_MOTION_FIELDS = _RESULT_FIELDS + ("accepted", "cancelled", "stopped", "state", "request_id",
    "sequence", "reason", "command_outcome_unknown", "turn_completed_stamp_ns")
_STATUS_FIELDS = _RESULT_FIELDS + ("model", "state", "camera_frames", "camera_window_size", "camera_source",
    "multiview_available", "multiview_max_sync_skew_ns", "execution_mode", "active_request_id",
    "tracking_request_id", "submitted_request_id", "inference_request_id", "model_state")


class _RpcRequest(NamedTuple):
    operation: str
    payload: Optional[dict] = None
    error: Optional[str] = None


def _parse_request(request):
    """Decode once so lane selection, dispatch and logging share the same operation."""
    try:
        if isinstance(request, bytes):
            request = request.decode("utf-8")
        if request in CACHE_READS:
            return _RpcRequest(request)
        if request.startswith("{"):
            payload = json.loads(request)
            operation = payload.get("op") if isinstance(payload, dict) else None
            if isinstance(operation, str) and operation in JSON_REQUEST_OPS:
                return _RpcRequest(operation, payload)
    except json.JSONDecodeError:
        pass
    except Exception as exc:
        return _RpcRequest("", error=type(exc).__name__)
    return _RpcRequest("")


def journal_status(node):
    """Logging availability is diagnostic metadata, never a bridge failure."""
    try:
        journal = getattr(node, "decision_journal", None)
        if journal is not None:
            return {"available": True, **journal.status()}
        return {"available": False, "error": getattr(node, "decision_journal_error", None)}
    except Exception as exc:
        return {"available": False, "error": type(exc).__name__}


def _metadata(value, keys):
    return {key: value[key] for key in keys if key in value
            and type(value[key]) in (str, int, float, bool, type(None))}


def _archive_metadata(value, keys, image_keys):
    result = _metadata(value, keys)
    images = value.get("images")
    if isinstance(images, list):
        result["images"] = [_metadata(frame, image_keys) for frame in images[:8] if isinstance(frame, dict)]
    return result


def _logged_arguments(request):
    if request.operation == "archive_information":
        return {"op": request.operation, **_archive_metadata(request.payload, _ARCHIVE_ARGUMENT_FIELDS, _IMAGE_FIELDS)}
    if request.operation in _MOTION_ARGUMENTS:
        arguments = _metadata(request.payload, _MOTION_ARGUMENTS[request.operation])
        tokens = request.payload.get("observation_tokens")
        if request.operation == "lightnav_navigate" and isinstance(tokens, list):
            arguments["observation_tokens"] = [token for token in tokens[:32] if isinstance(token, str)]
        return arguments
    return request.operation


def _logged_result(operation, response):
    if not isinstance(response, dict):
        return {}
    if operation in GIMBAL_WRITES:
        result = _metadata(response, _RESULT_FIELDS + ("camera", "accepted", "partial", "clamped",
                                                     "command_outcome_unknown"))
        if isinstance(response.get("targets_sent"), dict):
            result["targets_sent"] = _metadata(response["targets_sent"], GIMBAL_AXES)
        if isinstance(response.get("axes"), dict):
            result["axes"] = {name: _metadata(receipt, ("requested_target", "accepted_target", "readback", "outcome"))
                              for name, receipt in response["axes"].items()}
        return result
    if operation in MOTION_WRITES or operation == "lightnav_query":
        result = _metadata(response, _MOTION_FIELDS)
        if result.get("state") in {"prediction_failed", "publish_failed", "stop_unconfirmed"}:
            # The exception text may contain a connection URL or other private details.
            result["reason"] = result["state"]
        return result
    if operation == "lightnav_status":
        result = _metadata(response, _STATUS_FIELDS)
        for key in ("camera_sources", "multiview_sources"):
            if isinstance(response.get(key), list):
                result[key] = [value for value in response[key][:32] if isinstance(value, str)]
        result["inference_error_present"] = bool(response.get("inference_error"))
        result["multiview_config_error_present"] = bool(response.get("multiview_config_error"))
        return result
    if operation == "archive_information":
        result = _metadata(response, _RESULT_FIELDS)
        archive = response.get("information_archive")
        if isinstance(archive, dict):
            result["information_archive"] = _archive_metadata(archive, _ARCHIVE_RESULT_FIELDS,
                                                              _IMAGE_FIELDS + ("path", "status"))
        return result
    result = _metadata(response, _CAMERA_FIELDS)
    if any(key in response for key in ("image_base64", "jpeg_base64", "png_base64")):
        result["image_data_omitted"] = True
    heading = response.get("view_heading")
    if isinstance(heading, dict):
        result["view_heading"] = _metadata(heading, ("body_bearing_deg",))
    pose = response.get("view_pose")
    if isinstance(pose, dict):
        result["view_pose"] = _metadata(pose, ("capture_stamp_ns", "body_yaw_deg", "body_pitch_deg",
                                               "calibrated", "stamp_basis"))
    if operation == "snapshot" and isinstance(response.get("sensors"), dict):
        result["sensors"] = {sensor: _metadata(value, _CAMERA_FIELDS)
                             for sensor, value in response["sensors"].items() if isinstance(value, dict)}
    return result


def with_ingest_stamp(frame):
    stamp = frame.get("stamp_ns")
    if frame.get("ok") and type(stamp) is int and stamp > 0:
        frame["stamp_basis"] = "host_video_ingest"
        frame["view_heading"] = {"body_bearing_deg": 0.0}
    return frame


def with_pocket3_heading(frame, pocket3):
    if not frame.get("ok"):
        return frame
    capture = image_capture_stamp(frame)
    if capture is None:
        return frame
    frame["stamp_basis"] = "host_video_ingest"
    try:
        gimbal = pocket3.gimbal_at(capture)
    except Exception as exc:
        frame["gimbal"] = {"ok": False, "error": type(exc).__name__}
        return frame
    if gimbal is None:
        frame["gimbal"] = {"ok": False, "error": "pocket3_capture_pose_unavailable"}
    else:
        frame["gimbal"] = {"ok": True, "capture_stamp_ns": capture, **gimbal}
        mount_yaw = gimbal.get("mount_yaw_deg")
        yaw = math.remainder(gimbal["pan_deg"] + (mount_yaw or 0.0), 360.0)
        frame["view_pose"] = {"capture_stamp_ns": capture, "body_yaw_deg": yaw,
                              "body_pitch_deg": gimbal["tilt_deg"], "calibrated": mount_yaw is not None,
                              "stamp_basis": frame["stamp_basis"]}
        frame["view_heading"] = {"body_bearing_deg": round(yaw, 1)}
    return frame


def dispatch_request(request, node, navigation, pocket3, cfg):
    if not isinstance(request, _RpcRequest):
        request = _parse_request(request)
    operation, payload, _ = request
    if operation == "snapshot":
        response = node.snapshot()
        response["sensors"]["pocket3_state"] = pocket3.state()
        return response
    if operation in RGB_FRAME_SOURCES:
        source, read_frame = RGB_FRAME_SOURCES[operation]
        frame = getattr(node, read_frame)()
        if source in ("phone", "phone_hd"):
            frame = with_ingest_stamp(frame)
        elif source in ("pocket3", "pocket3_hd"):
            frame = with_pocket3_heading(frame, pocket3)
        elif source in ("pocket4", "pocket4_hd"):
            frame = with_ingest_stamp(frame)
            frame.pop("view_heading", None)  # Pocket 4 pan is relative to the body and left-positive.
            pocket4 = getattr(node, "pocket4", None)
            if pocket4 is not None:
                frame["gimbal"] = pocket4.state()
                state = frame["gimbal"]
                pan = state.get("pan_deg")
                if state.get("ok") and isinstance(pan, (float, int)):
                    frame["view_heading"] = {"body_bearing_deg": pan}
        if payload and payload.get("media") is True:
            if frame.get("ok"):
                capture = image_capture_stamp(frame)
                if capture is not None:
                    frame["capture_stamp_ns"] = capture
            return frame
        return navigation.bind_frame(source, frame) if navigation is not None else frame
    if operation == "pocket3_state":
        return pocket3.state()
    if operation == "pocket4_state":
        pocket4 = getattr(node, "pocket4", None)
        return pocket4.state() if pocket4 is not None else {"ok": False, "error": "pocket4_unavailable"}
    if operation in GIMBAL_WRITES:
        camera = active_pocket_camera()
        if operation == LEGACY_GIMBAL_WRITE and camera != "pocket4":
            return {"ok": False, "error": "pocket4_unavailable"}
        controller = {"pocket3": pocket3, "pocket4": getattr(node, "pocket4", None)}.get(camera)
        if controller is None:
            error = "pocket4_unavailable" if operation == LEGACY_GIMBAL_WRITE else "pocket_camera_unavailable"
            return {"ok": False, "error": error}
        if operation == GIMBAL_WRITE and payload.keys() - {"op", *_TASK_FIELDS, *GIMBAL_AXES}:
            return {"ok": False, "error": "invalid_pocket_targets", "camera": camera}
        response = controller.set_view({axis: payload[axis] for axis in GIMBAL_AXES if axis in payload})
        return {"camera": camera, **response} if operation == GIMBAL_WRITE else response
    if operation == "capabilities":
        return {"ok": True, "protocol_version": 3, "motion_backend": "lightnav",
                "information_archive": getattr(node, "information_archive", None) is not None,
                "decision_journal": journal_status(node)}
    if operation in MOTION_OPS or operation == PREVIEW_OP:
        return navigation.request(payload) if navigation else {"ok": False, "error": "lightnav_unavailable"}
    if operation == "archive_information":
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
    if not isinstance(request, _RpcRequest):
        request = _parse_request(request)
    if request.error is not None:
        return json.dumps({"ok": False, "error": "bridge_request_failed", "exception": request.error},
                          separators=(",", ":"))
    operation = request.operation
    journal = getattr(node, "decision_journal", None)
    context = None
    trace = _metadata(request.payload or {}, _TASK_FIELDS)
    has_task = (isinstance(trace.get("task_id"), str) and bool(trace["task_id"])
                and type(trace.get("task_started_at_ns")) is int and trace["task_started_at_ns"] > 0)
    payload = request.payload or {}
    media_read = operation in RGB_FRAME_SOURCES and payload.get("media") is True
    quiet_query = operation == "lightnav_query" and payload.get("quiet") is True
    if (journal is not None and not media_read and not quiet_query
            and (operation in LOGGED_OPS or (has_task and operation in TASK_LOGGED_OPS))):
        try:
            started_ns = time.monotonic_ns()
            rpc_id = uuid.uuid4().hex
            context = {**trace, "archive_model": "ros_bridge", "rpc_id": rpc_id,
                       "call_id": trace.get("call_id") or rpc_id, "operation": operation,
                       "arguments": _logged_arguments(request),
                       "queue_wait_ms": (round((started_ns - received_ns) / 1000000, 3)
                                         if received_ns is not None else None)}
            request_id = (request.payload or {}).get("request_id")
            if isinstance(request_id, str) and request_id:
                context["request_id"] = request_id
            safe_emit(journal, "rpc.started", **context)
            handler_started_ns = time.monotonic_ns()
        except Exception:
            context = None
    try:
        response = dispatch_request(request, node, navigation, pocket3, cfg)
        encoded = json.dumps(response, separators=(",", ":"), allow_nan=False)
    except Exception as exc:
        response = {"ok": False, "error": "bridge_request_failed",
                    "exception": type(exc).__name__}
        if operation in MOTION_WRITES or operation in GIMBAL_WRITES:
            # The handler may have dispatched before failing, or only its
            # reply encoding failed. Never report rejection or retry motion.
            response["command_outcome_unknown"] = True
        encoded = json.dumps(response, separators=(",", ":"), allow_nan=False)
    if context is not None:
        try:
            completed_ns = time.monotonic_ns()
            result = _logged_result(operation, response)
            request_id = result.get("request_id")
            if isinstance(request_id, str) and request_id:
                context["request_id"] = request_id
            arrival_ns = received_ns if received_ns is not None else started_ns
            context.update(result=result, handler_ms=round((completed_ns - handler_started_ns) / 1_000_000, 3),
                           elapsed_ms=round((completed_ns - arrival_ns) / 1_000_000, 3))
            image = (response.get("jpeg_base64")
                     if has_task and operation in RGB_FRAME_SOURCES and isinstance(response, dict) else None)
            if isinstance(image, str) and image and response.get("ok") and response.get("fresh", True):
                safe_emit_with_images(journal, "rpc.completed", (image,), **context,
                                      observation_id=rpc_id, image_sources=[RGB_FRAME_SOURCES[operation][0]])
            else:
                safe_emit(journal, "rpc.completed", **context)
        except Exception:
            pass
    return encoded


def serve_requests(socket, executor_thread, node, navigation, pocket3, cfg, ros_ok):
    # Serialize each command client. A camera receipt must not delay a motion stop.
    readers = ThreadPoolExecutor(max_workers=4, thread_name_prefix="bridge-read")
    commands = ThreadPoolExecutor(max_workers=1, thread_name_prefix="bridge-command")
    gimbal = ThreadPoolExecutor(max_workers=1, thread_name_prefix="bridge-gimbal")
    preview = ThreadPoolExecutor(max_workers=1, thread_name_prefix="bridge-preview")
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
                request = _parse_request(frames[-1])
                if request.operation in CACHE_READS or request.operation in CACHE_READ_OPS:
                    pool = readers
                elif request.operation in GIMBAL_WRITES:
                    pool = gimbal
                elif request.operation == PREVIEW_OP:
                    pool = preview
                else:
                    pool = commands
                future = pool.submit(encode_response, request, node, navigation, pocket3, cfg, received_ns)
                # Preserve the REQ identity/delimiter (and optional request ID).
                # Only this thread touches the ZeroMQ socket.
                pending[future] = frames[:-1]
    finally:
        for future in pending:
            future.cancel()
        readers.shutdown(wait=True)
        commands.shutdown(wait=True)
        gimbal.shutdown(wait=True)
        preview.shutdown(wait=True)


def main():
    if not ROS_AVAILABLE:
        raise SystemExit("ROS2 Python modules not found. Run this with hiking_deploy_g1/setup_g1_foxy.sh sourced.")
    cfg = Settings()
    if cfg.motion_backend != "lightnav":
        raise SystemExit("VLN_MOTION_BACKEND must be lightnav")
    os.environ["ROS_DOMAIN_ID"] = cfg.ros_domain_id
    rclpy.init()
    node = RosSensorNode(
        cfg.joystick_topic,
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
    # Initialization failure affects only archive metadata.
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
        node.decision_journal = DecisionJournal("ros_bridge", archive_model="ros_bridge")
    except Exception as exc:
        node.decision_journal_error = type(exc).__name__
    safe_emit(node.decision_journal, "bridge.started", motion_backend=cfg.motion_backend)
    from .lightnav_ros import LightNavRosBridge
    navigation = LightNavRosBridge(node)
    node.lightnav_frame = navigation.add_frame
    node.create_timer(0.1, navigation.poll_color_frame)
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
