"""ROS Foxy transport for body-relative LightNav trajectories."""

import base64
import binascii
from collections import OrderedDict
import json
import threading
import uuid

from .decision_journal import safe_emit
from .lightnav import LightNavNavigation
from .lightnav_multiview import LightNavMultiviewClient


class LightNavRosBridge:
    def __init__(self, node):
        from geometry_msgs.msg import Pose2D
        from plan_interfaces.msg import MincoTrajectory
        from plan_interfaces.srv import CancelLightNavTracking
        from std_msgs.msg import String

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
        capture = frame.get("stamp_ns")
        if frame.get("source") == "zmq":
            capture = frame.get("capture_time_ns") if frame.get("clock") == "unix_time" else None
        if type(capture) is not int or capture <= 0:
            capture = None
        try:
            return stamp, base64.b64decode(encoded, validate=True), capture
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
        if not isinstance(value, dict) or value.get("session_id") != self.session_id:
            return
        generation = value.get("generation")
        if type(generation) is not int:
            return
        with self.publish_lock:
            request_id = self.generations.get(generation)
        if request_id:
            self.navigation.update_tracker_status({**value, "request_id": request_id,
                                                   "trajectory_sequence": generation})

    def publish(self, curve):
        with self.publish_lock:
            command_stamp = max(self.node.get_clock().now().nanoseconds, self.last_command_stamp + 1)
            path = self.MincoTrajectory()
            path.header.stamp.sec, path.header.stamp.nanosec = divmod(command_stamp, 1_000_000_000)
            path.header.frame_id = "g1_base_link"
            path.navigation_session = self.session_id
            path.navigation_generation = curve.sequence
            path.goal_id = curve.request_id
            path.waypoints = [self.Pose2D(x=float(point.x), y=float(point.y), theta=float(point.yaw))
                              for point in curve.waypoints]
            path.waypoint_dt_s = curve.waypoint_dt_s
            self.last_command_stamp = command_stamp
            self.last_generation = curve.sequence
            self.generations[curve.sequence] = curve.request_id
            if len(self.generations) > 64:
                self.generations.popitem(last=False)
            self.trajectory.publish(path)
            safe_emit(getattr(self.node, "decision_journal", None), "lightnav.request.state",
                      request_id=curve.request_id, generation=curve.sequence, state="published")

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
        owner = payload.get("owner_id")
        if not isinstance(owner, str) or not owner:
            return {"ok": False, "error": "session_owner_missing"}
        if operation == "lightnav_navigate":
            tokens = payload.get("observation_tokens")
            if "observation_tokens" not in payload and "observation_token" in payload:
                tokens = [payload["observation_token"]]
            result = self.navigation.navigate(payload["instruction"], tokens)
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

    def close(self):
        self.navigation.close()
