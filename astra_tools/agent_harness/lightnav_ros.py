"""ROS Foxy transport for body-relative LightNav trajectories."""

import base64
import binascii
from collections import OrderedDict
import json
import re
import threading
import uuid

from .decision_journal import safe_emit
from .config import RGB_CAMERA_OPERATIONS
from .lightnav import LightNavFrame, LightNavNavigation, MAX_REQUEST_BYTES, ViewPose
from .lightnav_multiview import LightNavMultiviewClient


MAX_SELECTED_FRAMES = 4


def image_capture_stamp(frame):
    capture = frame.get("stamp_ns")
    if frame.get("source") == "zmq":
        capture = frame.get("capture_time_ns") if frame.get("clock") == "unix_time" else None
    return capture if type(capture) is int and capture > 0 else None


class LightNavRosBridge:
    def __init__(self, node):
        from geometry_msgs.msg import Pose2D
        from plan_interfaces.msg import MincoTrajectory
        from plan_interfaces.srv import CancelLightNavTracking
        from rclpy.qos import QoSProfile, QoSDurabilityPolicy
        from std_msgs.msg import String, UInt64

        self.node = node
        self.Pose2D = Pose2D
        self.MincoTrajectory = MincoTrajectory
        self.CancelLightNavTracking = CancelLightNavTracking
        self.trajectory = node.create_publisher(MincoTrajectory, "/minco_trajectory", 10)
        self.cancel = node.create_client(CancelLightNavTracking, "/g1/navigation/lightnav_cancel")
        self.session_id = uuid.uuid4().hex
        self.last_generation = 0
        self.last_command_stamp = 0
        self.generations = OrderedDict()
        self.request_owners = OrderedDict()
        self.closed_owners = OrderedDict()
        self.motion_owner = None
        self.publish_lock = threading.Lock()
        self.multiview_config_error = None
        try:
            multiview = LightNavMultiviewClient.from_environment()
        except (OSError, ValueError, RuntimeError) as error:
            self.multiview_config_error = str(error)
            node.get_logger().warning("LightNav multiview configuration: " + self.multiview_config_error)
            multiview = None
        self.navigation = LightNavNavigation(publish=self.publish, cancel_tracker=self.cancel_tracker,
                                             multiview=multiview, journal=getattr(node, "decision_journal", None))
        self.status_subscription = node.create_subscription(
            String, "/g1/controller/status", self.on_tracker_status, 10)
        self._manual_changed = threading.Condition()
        self._manual_boot = None
        self._manual_seen = 0
        self._manual_pending = 0
        self._manual_to_clear = 0
        self._manual_cleared = 0
        self._manual_active = False
        self._manual_closed = False
        self._manual_ack = node.create_publisher(UInt64, "/g1/navigation/manual_cancel_ack", 1)
        self._manual_status = node.create_subscription(
            String, "/g1/navigation/bridge_state", self.on_manual_status,
            QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self._manual_thread = threading.Thread(target=self._manual_cancellations, args=(UInt64,),
                                               name="lightnav-manual-cancel", daemon=True)
        self._manual_thread.start()

    def add_frame(self, source, stamp_ns, jpeg, capture_stamp_ns=None):
        self.navigation.add_frame(source, stamp_ns, jpeg, capture_stamp_ns)

    @staticmethod
    def _image_data(frame):
        # Order refreshed frames on the same host clock used by the sensor cache.
        stamp = frame.get("receive_time_ns")
        if type(stamp) is not int or stamp <= 0:
            stamp = frame.get("stamp_ns")
        if type(stamp) is not int or stamp <= 0:
            raise ValueError("image_stamp_missing")
        encoded = frame.get("jpeg_base64")
        if not isinstance(encoded, str) or not encoded:
            raise ValueError("navigation_image_unavailable")
        try:
            return stamp, base64.b64decode(encoded, validate=True), image_capture_stamp(frame)
        except (binascii.Error, ValueError) as error:
            raise ValueError("invalid_navigation_image") from error

    def bind_frame(self, source, frame):
        if not frame.get("ok") or not frame.get("fresh", True):
            return frame
        token = uuid.uuid4().hex
        try:
            stamp, jpeg, capture = self._image_data(frame)
            ready = self.navigation.bind_observation(token, source, stamp, jpeg, capture)
        except ValueError as error:
            frame["navigation_observation_error"] = str(error)
        else:
            if ready:
                frame["observation_token"] = token
                if capture is not None:
                    frame["capture_stamp_ns"] = capture
            else:
                frame["navigation_observation_error"] = "navigation_image_unavailable"
        return frame

    def poll_color_frame(self):
        if "color" not in self.navigation.active_sources():
            return
        frame = self.node.color_frame()
        if frame.get("ok") and frame.get("fresh", True):
            try:
                stamp, jpeg, capture = self._image_data(frame)
            except ValueError:
                return
            self.add_frame("color", stamp, jpeg, capture)

    def on_tracker_status(self, message):
        try:
            value = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(value, dict):
            return
        generation = value.get("generation")
        curve = None
        if value.get("session_id") == self.session_id and type(generation) is int:
            with self.publish_lock:
                curve = self.generations.get(generation)
        if curve is not None:
            status = {**value, "request_id": curve.request_id, "trajectory_sequence": generation}
            if curve.archive_context.get("task_id") and value.get("has_path") is True:
                position = self._cached_position()
                if position is not None:
                    status["measured_position"] = position
            self.navigation.update_tracker_status(status)
        elif value.get("turn_completed_stamp_ns"):
            self.navigation.update_tracker_status({"turn_completed_stamp_ns": value["turn_completed_stamp_ns"]})

    def _cached_position(self):
        try:
            fix = self.node.gps_fix()
            if isinstance(fix, dict) and fix.get("ok") is True:
                return {"source": "phone_gps", **{key: fix[key] for key in (
                    "coordinate_system", "latitude", "longitude", "altitude", "altitude_unit", "stamp_ns",
                    "receive_time_ns", "fix_age_ms", "position_covariance", "position_covariance_type",
                ) if key in fix}}
        except Exception:
            pass
        return None

    def on_manual_status(self, message):
        try:
            value = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(value, dict) or value.get("sdk_status_seen") is not True:
            return
        takeover = value.get("manual_takeover_id")
        pending = value.get("manual_cancel_pending") is True
        if type(takeover) is not int or not 0 <= takeover < 2**64 or (pending and not takeover):
            return
        boot = value.get("boot_id")
        with self._manual_changed:
            if self._manual_closed or (takeover < self._manual_seen and (takeover or boot == self._manual_boot)):
                return
            self._manual_boot = boot
            self._manual_seen = takeover
            self._manual_pending = takeover if pending else 0
            self._manual_active = value.get("remote_active") is True
            if pending and takeover != self._manual_cleared:
                self._manual_to_clear = takeover
            self._refresh_manual_block()
            self._manual_changed.notify()

    def _refresh_manual_block(self):
        self.navigation.set_manual_blocked(bool(self._manual_to_clear or self._manual_pending or self._manual_active))

    def _manual_cancellations(self, ack_type):
        # The ROS executor must remain available to receive the tracker service reply.
        while True:
            with self._manual_changed:
                self._manual_changed.wait_for(lambda: self._manual_closed or self._manual_to_clear or self._manual_pending)
                if self._manual_closed:
                    return
                to_clear = self._manual_to_clear
                takeover = to_clear or self._manual_pending
            cleared = to_clear and self.navigation.manual_takeover()["ok"]
            with self._manual_changed:
                if cleared:
                    if self._manual_to_clear == takeover:
                        self._manual_to_clear = 0
                    self._manual_cleared = takeover
                    self._refresh_manual_block()
                if not self._manual_closed and self._manual_pending == self._manual_cleared == takeover:
                    self._manual_ack.publish(ack_type(data=takeover))
                state = self._manual_to_clear, self._manual_pending
                self._manual_changed.wait_for(
                    lambda: self._manual_closed or (self._manual_to_clear, self._manual_pending) != state, timeout=0.25)

    def publish(self, curve):
        with self.publish_lock:
            command_stamp = max(self.node.get_clock().now().nanoseconds, self.last_command_stamp + 1)
            path = self.MincoTrajectory()
            path.header.stamp.sec, path.header.stamp.nanosec = divmod(command_stamp, 1_000_000_000)
            path.header.frame_id = "g1_base_link"
            path.navigation_session = self.session_id
            path.navigation_generation = curve.sequence
            path.goal_id = curve.request_id
            path.observation_capture_stamp_ns = curve.observation_capture_stamp_ns
            path.turn_angle_rad = curve.turn_angle_rad
            path.waypoints = [self.Pose2D(x=float(point.x), y=float(point.y), theta=float(point.yaw))
                              for point in curve.waypoints]
            path.waypoint_dt_s = curve.waypoint_dt_s
            self.last_command_stamp = command_stamp
            self.last_generation = curve.sequence
            self.generations[curve.sequence] = curve
            if len(self.generations) > 64:
                self.generations.popitem(last=False)
            self.trajectory.publish(path)
            turn = {"turn_angle_rad": curve.turn_angle_rad} if curve.turn_angle_rad else {}
            safe_emit(getattr(self.node, "decision_journal", None), "lightnav.request.state",
                      archive_model="ros_bridge", request_id=curve.request_id, attempt_id=curve.attempt_id,
                      generation=curve.sequence, state="published", topic="/minco_trajectory",
                      command_stamp_ns=command_stamp, frame_stamp_ns=curve.stamp_ns,
                      waypoint_source="netnav" if turn else "lightnav", waypoint_frame=path.header.frame_id,
                      waypoint_dt_s=curve.waypoint_dt_s,
                      waypoints=[[point.x, point.y, point.yaw] for point in curve.waypoints],
                      **turn, **curve.archive_context)

    def cancel_tracker(self):
        with self.publish_lock:
            generation = self.last_generation
        if not self.cancel.service_is_ready():
            return {"stopped": False, "reason": "lightnav_tracker_cancel_unavailable"}
        request = self.CancelLightNavTracking.Request()
        request.session_id = self.session_id
        request.through_generation = generation
        done = threading.Event()
        future = self.cancel.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(2):
            return {"stopped": False, "reason": "lightnav_tracker_cancel_timeout"}
        reply = future.result()
        if reply is None:
            return {"stopped": False, "reason": "lightnav_tracker_cancel_failed"}
        return {"stopped": bool(reply.stopped), "reason": reply.reason}

    def request(self, payload):
        operation = payload["op"]
        if operation == "lightnav_status":
            status = self.navigation.status()
            if self.multiview_config_error is not None:
                status["multiview_config_error"] = self.multiview_config_error
            return status
        context = {key: payload[key] for key in ("task_id", "task_started_at_ns", "source", "call_id")
                   if key in payload}
        if operation == "netnav_preview":
            try:
                instruction, frames = self._selected_input(payload)
            except ValueError as error:
                return {"ok": False, "state": "failed", "reason": str(error),
                        "motion_issued": False, "candidates": []}
            return self.navigation.preview_selected(instruction, frames, **context)
        owner = payload.get("owner_id")
        if not isinstance(owner, str) or not owner:
            return {"ok": False, "error": "session_owner_missing"}
        if operation in ("lightnav_navigate", "netnav_navigate", "netnav_turn"):
            if owner in self.closed_owners:
                return {"ok": False, "reason": "session_closed"}
            if operation == "lightnav_navigate":
                tokens = payload.get("observation_tokens")
                if "observation_tokens" not in payload and "observation_token" in payload:
                    tokens = [payload["observation_token"]]
                result = self.navigation.navigate(payload["instruction"], tokens, **context)
            else:
                if not self.cancel.service_is_ready():
                    return {"ok": False, "reason": "motion_executor_unavailable"}
                if self.motion_owner is not None and self.motion_owner != owner:
                    state = self.navigation.status()
                    if any(state.get(field) for field in ("active_request_id", "tracking_request_id",
                                                          "submitted_request_id")):
                        return {"ok": False, "reason": "motion_session_busy"}
                if operation == "netnav_turn":
                    result = self.navigation.turn(payload.get("angle_deg"), **context)
                else:
                    result = self._navigate_selected(payload, context)
            request_id = result.get("request_id")
            if request_id:
                self.request_owners[request_id] = owner
                if len(self.request_owners) > 4096:
                    self.request_owners.popitem(last=False)
            if result.get("ok") and request_id:
                self.motion_owner = owner
                result["accepted"] = True
            return result
        if operation == "lightnav_query":
            request_id = payload["request_id"]
            if self.request_owners.get(request_id) != owner:
                return {"ok": False, "error": "request_id_unknown"}
            return self.navigation.query(request_id)
        if operation == "lightnav_stop":
            if payload.get("close_session") is True:
                self.closed_owners[owner] = None
                self.closed_owners.move_to_end(owner)
                if len(self.closed_owners) > 4096:
                    self.closed_owners.popitem(last=False)
            if self.motion_owner != owner:
                if self.motion_owner is None and owner not in self.request_owners.values():
                    return {"ok": False, "cancelled": False, "error": "session_motion_unknown",
                            "command_outcome_unknown": True}
                return {"ok": True, "cancelled": False, "reason": "no_session_motion"}
            result = self.navigation.stop(payload["reason"])
            if result.get("ok"):
                self.motion_owner = None
            return result
        return {"ok": False, "error": "unknown_operation"}

    def _navigate_selected(self, payload, context):
        try:
            instruction, frames = self._selected_input(payload)
        except ValueError as error:
            return {"ok": False, "reason": str(error)}
        if "frames" in payload:
            return self.navigation.navigate_selected_frames(instruction, frames, **context)
        frame = frames[0]
        if frame.view_pose is not None:
            context = {**context, "view_pose": frame.view_pose}
        return self.navigation.navigate_selected(instruction, frame.frame_id, frame.source, frame.jpeg,
                                                 frame.capture_stamp_ns, **context)

    @staticmethod
    def _selected_input(payload):
        instruction = payload.get("instruction")
        if not isinstance(instruction, str) or not 0 < len(instruction.strip()) <= 2000:
            raise ValueError("invalid_instruction")
        inputs = payload.get("frames", [payload])
        if not isinstance(inputs, list) or not 1 <= len(inputs) <= MAX_SELECTED_FRAMES:
            raise ValueError("invalid_selected_frames")
        frames, total_encoded_bytes = [], 0
        for item in inputs:
            if not isinstance(item, dict):
                raise ValueError("invalid_selected_frame")
            frame_id = item.get("frame_id")
            camera_source = item.get("camera_source")
            capture_stamp_ns = item.get("capture_stamp_ns")
            if (not isinstance(frame_id, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,80}", frame_id)
                    or not isinstance(camera_source, str) or camera_source not in RGB_CAMERA_OPERATIONS
                    or type(capture_stamp_ns) is not int or not 0 < capture_stamp_ns < 2**64):
                raise ValueError("invalid_selected_frame")
            encoded = item.get("jpeg_base64")
            if not isinstance(encoded, str) or not encoded:
                raise ValueError("invalid_navigation_image")
            total_encoded_bytes += len(encoded)
            if total_encoded_bytes >= MAX_REQUEST_BYTES:
                raise ValueError("invalid_navigation_image")
            try:
                jpeg = base64.b64decode(encoded, validate=True)
            except (binascii.Error, ValueError) as error:
                raise ValueError("invalid_navigation_image") from error
            if not jpeg.startswith(b"\xff\xd8"):
                raise ValueError("invalid_navigation_image")
            pose = ViewPose.from_payload(item.get("view_pose"), capture_stamp_ns)
            frames.append(LightNavFrame(camera_source, capture_stamp_ns, jpeg, capture_stamp_ns, frame_id, pose))
        if len({frame.frame_id for frame in frames}) != len(frames):
            raise ValueError("duplicate_selected_frame")
        return instruction.strip(), tuple(frames)

    def close(self):
        with self._manual_changed:
            self._manual_closed = True
            self._manual_changed.notify()
        self._manual_thread.join(timeout=2.2)
        self.navigation.close()
