"""ROS Foxy transport for body-relative LightNav trajectories."""

from collections import OrderedDict
import json
import threading
import uuid

from .decision_journal import safe_emit
from .lightnav import LightNavNavigation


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
        self.navigation = LightNavNavigation(publish=self.publish, cancel_tracker=self.cancel_tracker,
                                             journal=getattr(node, "decision_journal", None))
        self.status_subscription = node.create_subscription(
            String, "/g1/controller/status", self.on_tracker_status, 10)

    def add_frame(self, stamp_ns, jpeg):
        self.navigation.add_frame(stamp_ns, jpeg)

    def bind_frame(self, frame):
        if not frame.get("ok"):
            return frame
        stamp = frame.get("stamp_ns")
        if type(stamp) is not int or stamp <= 0:
            frame["navigation_observation_error"] = "image_stamp_missing"
            return frame
        token = uuid.uuid4().hex
        try:
            ready = self.navigation.bind_observation(token, stamp)
        except ValueError as error:
            frame["navigation_observation_error"] = str(error)
        else:
            if ready:
                frame["observation_token"] = token
            else:
                frame["navigation_observation_error"] = "continuous_camera_observation_unavailable"
        return frame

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
            return self.navigation.status()
        owner = payload.get("owner_id")
        if not isinstance(owner, str) or not owner:
            return {"ok": False, "error": "session_owner_missing"}
        if operation == "lightnav_navigate":
            result = self.navigation.navigate(payload["instruction"], payload["observation_token"])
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
