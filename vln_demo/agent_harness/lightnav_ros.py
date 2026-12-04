"""ROS Foxy transport for LightNav and the existing forward tracker."""

from collections import OrderedDict
import json
import math
import threading
import uuid

from .lightnav import LightNavNavigation


class LightNavRosBridge:
    def __init__(self, node):
        from geometry_msgs.msg import Point, PoseStamped
        from nav_msgs.msg import Odometry
        from plan_interfaces.msg import MincoTrajectory
        from plan_interfaces.srv import CancelLightNavTracking
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        self.node = node
        self.Point = Point
        self.PoseStamped = PoseStamped
        self.MincoTrajectory = MincoTrajectory
        self.CancelLightNavTracking = CancelLightNavTracking
        self.goal = node.create_publisher(PoseStamped, "/g1/goal_pose", 10)
        self.trajectory = node.create_publisher(MincoTrajectory, "/minco_trajectory", 10)
        self.cancel = node.create_client(CancelLightNavTracking, "/g1/navigation/lightnav_cancel")
        self.session_id = uuid.uuid4().hex
        self.last_generation = 0
        self.last_command_stamp = 0
        self.generations = OrderedDict()
        self.request_owners = OrderedDict()
        self.motion_owner = None
        self.publish_lock = threading.Lock()
        self.navigation = LightNavNavigation(publish=self.publish, cancel_tracker=self.cancel_tracker)
        self.subscriptions = [
            node.create_subscription(Odometry, "/Odometry_to_base_link", self.on_odom, qos_profile_sensor_data),
            node.create_subscription(String, "/g1/controller/status", self.on_tracker_status, 10),
        ]

    def pose_at(self, stamp_ns):
        return self.navigation.pose_at(stamp_ns)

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

    def on_odom(self, message):
        pose = message.pose.pose
        q = pose.orientation
        size = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if not math.isfinite(size) or size < 1e-6 or message.child_frame_id != "g1_base_link":
            return
        x, y, z, w = (value / size for value in (q.x, q.y, q.z, q.w))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        self.navigation.add_odometry(stamp, pose.position.x, pose.position.y, yaw, message.header.frame_id)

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
            goal, path = self.PoseStamped(), self.MincoTrajectory()
            goal.header.stamp.sec, goal.header.stamp.nanosec = divmod(command_stamp, 1_000_000_000)
            goal.header.frame_id = curve.frame_id
            goal.pose.position.x = curve.waypoints[-1].x
            goal.pose.position.y = curve.waypoints[-1].y
            goal.pose.orientation.z = math.sin(curve.waypoints[-1].yaw / 2)
            goal.pose.orientation.w = math.cos(curve.waypoints[-1].yaw / 2)
            path.header = goal.header
            path.navigation_session = self.session_id
            path.navigation_generation = curve.sequence
            path.goal_id = curve.request_id
            path.head_position = [curve.origin.x, curve.origin.y, 0.]
            path.tail_position = [goal.pose.position.x, goal.pose.position.y, 0.]
            path.points = [self.Point(x=point.x, y=point.y) for point in curve.waypoints[:-1]]
            path.piece_n = len(curve.waypoints)
            path.times = [curve.waypoint_dt_s] * path.piece_n
            path.waypoint_yaws = [curve.origin.yaw, *(point.yaw for point in curve.waypoints)]
            path.terminal_yaw = path.waypoint_yaws[-1]
            path.has_terminal_yaw = True
            self.last_command_stamp = command_stamp
            self.last_generation = curve.sequence
            self.generations[curve.sequence] = curve.request_id
            if len(self.generations) > 64:
                self.generations.popitem(last=False)
            self.goal.publish(goal)
            self.trajectory.publish(path)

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
