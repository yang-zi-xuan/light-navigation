"""ROS transport for chronological LightNav tracks, cancellation and acknowledgements."""
from collections import OrderedDict
import io
import json
import re
import threading
import time
import uuid

from .decision_journal import default_log_dir, safe_emit
from .lightnav import LightNavNavigation
from .lightnav_round import RoundArchive


def image_capture_stamp(frame):
    capture = frame.get("stamp_ns")
    if frame.get("source") == "zmq":
        capture = frame.get("capture_time_ns") if frame.get("clock") == "unix_time" else None
    return capture if type(capture) is int and capture > 0 else None


def panorama_frame(message, received_ns=None):
    """Read the driver's body-forward stitched JPEG without decoding or resampling it."""
    from PIL import Image, UnidentifiedImageError

    received = time.monotonic_ns() if received_ns is None else received_ns
    if message.header.frame_id != "insta360_panorama_optical":
        raise ValueError("expected a stitched Insta360 panorama")
    stamp = message.header.stamp
    capture = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    if capture <= 0:
        raise ValueError("missing Insta360 G1 SDK ingress timestamp")
    jpeg = bytes(message.data)
    if not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
        raise ValueError("invalid Insta360 JPEG")
    try:
        with Image.open(io.BytesIO(jpeg)) as image:
            width, height = image.size
            if image.format != "JPEG" or width != 2 * height:
                raise ValueError("expected a 2:1 equirectangular JPEG")
    except (UnidentifiedImageError, OSError, SyntaxError) as exc:
        raise ValueError("invalid Insta360 JPEG") from exc
    timing = dict(state="g1_sdk_ingress", stamp_basis="g1_sdk_ingress", header_stamp_ns=capture,
                  frame_id=message.header.frame_id, width=width, height=height,
                  projection="equirectangular", center_bearing_body_rad=0.0)
    return received, jpeg, capture, timing


class PhoneFrameJoin:
    """Join camera pixels and the encoder clock proof by exact ROS header stamp."""

    def __init__(self):
        self.lock = threading.Lock()
        self.images = OrderedDict()
        self.timings = OrderedDict()
        self.last_match = 0
        self.skipped = 0
        self.invalid = 0

    def image(self, received, capture, jpeg):
        if type(capture) is not int or capture <= 0:
            with self.lock:
                self.skipped += 1
            return None
        with self.lock:
            if capture <= self.last_match:
                return None
            self.images[capture] = (received, jpeg)
            if len(self.images) > 12:
                self.images.popitem(last=False)
                self.skipped += 1
            return self._take(capture)

    def timing(self, sample):
        if not isinstance(sample, dict):
            return None
        stamp = sample.get("header_stamp_ns")
        if (sample.get("state") != "mapped" or type(stamp) is not int or stamp <= 0 or
                type(sample.get("capture_unix_ns")) is not int or sample["capture_unix_ns"] != stamp):
            with self.lock:
                self.invalid += 1
            return None
        with self.lock:
            if stamp <= self.last_match:
                return None
            self.timings[stamp] = sample
            if len(self.timings) > 32:
                self.timings.popitem(last=False)
            return self._take(stamp)

    def _take(self, stamp):
        if stamp not in self.images or stamp not in self.timings:
            return None
        self.last_match = stamp
        received, jpeg = self.images.pop(stamp)
        proof = self.timings.pop(stamp)
        for earlier in tuple(self.images):
            if earlier < stamp:
                self.images.pop(earlier)
                self.skipped += 1
        for earlier in tuple(self.timings):
            if earlier < stamp:
                self.timings.pop(earlier)
        return received, jpeg, stamp, proof

    def status(self):
        with self.lock:
            return dict(last_mapped_capture_ns=self.last_match, pending_images=len(self.images),
                        dropped_unmatched=self.skipped, invalid_timing=self.invalid)


class LightNavRosBridge:
    def __init__(self, node, *, preview=False, archive=None, require_localization=True, odometry_source=None,
                 phone_navigation=None):
        from geometry_msgs.msg import Pose2D
        from plan_interfaces.msg import LightNavTrajectory
        from plan_interfaces.srv import CancelLightNavTracking
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String

        self.node = node
        self.preview = preview
        self.shadow = None
        self.Pose2D = Pose2D
        self.Trajectory = LightNavTrajectory
        self.CancelLightNavTracking = CancelLightNavTracking
        self.session_id = uuid.uuid4().hex
        self.last_generation = 0
        self.last_command_stamp = 0
        self.generations = OrderedDict()
        self.request_owners = OrderedDict()
        self.closed_owners = OrderedDict()
        self.motion_owner = None
        self.publish_lock = threading.Lock()
        self.topic = "/lightnav/preview/trajectory" if preview else "/lightnav/trajectory"
        self.trajectory = node.create_publisher(LightNavTrajectory, self.topic, 10)
        self.cancel = node.create_client(CancelLightNavTracking,
            "/lightnav/preview/cancel" if preview else "/g1/navigation/lightnav_cancel")
        self.journal = getattr(node, "decision_journal", None)
        self.archive = archive
        self.owns_archive = archive is None
        if self.owns_archive:
            try:
                self.archive = RoundArchive(default_log_dir())
            except Exception as error:
                node.get_logger().warning("LightNav round archive unavailable: " + type(error).__name__)
        self.frame_join = PhoneFrameJoin()
        self.timing_subscription = node.create_subscription(
            String, "/sensors/phone/frame_timing", self.on_frame_timing, qos_profile_sensor_data)
        self.navigation = LightNavNavigation(self.publish, self.cancel_tracker,
                                            round_sink=self.archive_round if self.archive is not None else None,
                                            journal=self.journal, require_localization=require_localization,
                                            odometry_source=odometry_source,
                                            phone_navigation=phone_navigation or node.phone_navigation)
        self.status_subscription = node.create_subscription(
            String, "/lightnav/preview/status" if preview else "/g1/controller/status", self.on_tracker_status, 10)
        if preview:
            return
        from rclpy.qos import QoSProfile, QoSDurabilityPolicy
        from std_msgs.msg import UInt64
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


    def add_frame(self, source, stamp_ns, jpeg, capture_stamp_ns=None, frame_timing=None):
        if source == "phone":
            self._deliver_frame(source, self.frame_join.image(stamp_ns, capture_stamp_ns, jpeg))
        elif source == "insta360":
            self._deliver_frame(source, (stamp_ns, jpeg, capture_stamp_ns, frame_timing))

    def _deliver_frame(self, source, matched):
        if matched is not None:
            self.navigation.add_frame(source, *matched)
            if self.shadow is not None:
                self.shadow.navigation.add_frame(source, *matched)

    def on_frame_timing(self, message):
        try:
            item = json.loads(message.data)
        except (ValueError, TypeError):
            return
        self._deliver_frame("phone", self.frame_join.timing(item))

    def archive_round(self, record, jpeg):
        timing = record.get("frame_timing") or {}
        self.archive(dict(record, frame_timing=timing,
                          clock_source=timing.get("state") or "unverified_ros_image_header"), jpeg)

    def on_tracker_status(self, message):
        try:
            value = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if not isinstance(value, dict) or value.get("odometry_source") != self.navigation.odometry_source:
            return
        self.on_tracker_report(value)

    def on_tracker_report(self, value):
        # The odometry buffer belongs to the tracker even before its first owned trajectory.
        self.navigation.update_localization(value)
        with self.publish_lock:
            if value.get("session_id") != self.session_id:
                return
            curve = self.generations.get(value.get("generation"))
        if curve is None or value.get("localization_revision_ns") != curve.localization_revision_ns:
            return
        status = dict(value, request_id=curve.request_id, trajectory_sequence=curve.sequence)
        self.navigation.update_tracker_status(status)
        feedback = dict(status, task_id=curve.request_id, task_started_at_ns=curve.task_started_at_ns,
                        inference_sequence=curve.inference_sequence, preview=self.preview)
        safe_emit(self.journal, "lightnav.tracker.feedback", archive_model="lightnav", **feedback)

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
            stamp = max(self.node.get_clock().now().nanoseconds, self.last_command_stamp + 1)
            path = self.Trajectory()
            path.header.stamp.sec, path.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
            path.header.frame_id = "g1_base_link"
            path.navigation_session = self.session_id
            path.navigation_generation = curve.sequence
            path.inference_sequence = curve.inference_sequence
            path.goal_id = curve.request_id
            path.observation_capture_stamp_ns = curve.observation_capture_stamp_ns
            path.localization_revision_ns = curve.localization_revision_ns
            path.waypoints = [self.Pose2D(x=float(p.x), y=float(p.y), theta=float(p.yaw)) for p in curve.waypoints]
            path.waypoint_dt_s = curve.waypoint_dt_s
            self.last_command_stamp = stamp
            self.last_generation = curve.sequence
            self.generations[curve.sequence] = curve
            if len(self.generations) > 64:
                self.generations.popitem(last=False)
            self.trajectory.publish(path)

    def cancel_tracker(self, expected_localization_revision_ns=0, observation_capture_stamp_ns=0):
        with self.publish_lock:
            generation = self.last_generation
        if not self.cancel.service_is_ready():
            if self.preview and self.trajectory.get_subscription_count() == 0:
                return {"stopped": True, "reason": "preview_inference_ended", "tracker_attached": False,
                        "motion_issued": False}
            return {"stopped": False, "reason": "lightnav_tracker_cancel_unavailable"}
        request = self.CancelLightNavTracking.Request()
        request.session_id = self.session_id
        request.through_generation = generation
        request.expected_localization_revision_ns = expected_localization_revision_ns
        request.observation_capture_stamp_ns = observation_capture_stamp_ns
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
        owner = payload.get("owner_id")
        if operation == "netnav_preview" and not self.preview:
            if self.shadow is None:
                self.shadow = LightNavRosBridge(self.node, preview=True, archive=self.archive, require_localization=False,
                                                odometry_source=self.navigation.odometry_source)
            return self.shadow.request(dict(payload, op="lightnav_navigate"))
        if operation == "lightnav_status":
            target = self.shadow if owner and self.shadow and self.shadow.motion_owner == owner else self
            status = target.navigation.status()
            if self.shadow:
                preview_status = status if target is self.shadow else self.shadow.navigation.status()
                status["preview_active_request_id"] = preview_status["active_request_id"]
            if target.preview:
                status["preview"] = True
            if status["camera_source"] == "phone":
                status["frame_sync"] = self.frame_join.status()
            else:
                status["frame_sync"] = {"stamp_basis": "g1_sdk_ingress",
                                        "last_ingress_ns": status["latest_capture_stamp_ns"]}
            return status
        if not isinstance(owner, str) or not owner:
            return {"ok": False, "error": "session_owner_missing"}
        if operation == "lightnav_navigate":
            context_fields = ("task_id", "task_started_at_ns", "source", "call_id", "amap_target_request_id")
            if payload.keys() - {"owner_id", "op", "instruction", "camera_source", *context_fields}:
                return {"ok": False, "reason": "invalid_arguments"}
            if "amap_target_request_id" in payload and (
                    not isinstance(payload["amap_target_request_id"], str) or
                    not re.fullmatch(r"[A-Za-z0-9_-]{1,100}", payload["amap_target_request_id"])):
                return {"ok": False, "reason": "invalid_arguments"}
            if owner in self.closed_owners:
                return {"ok": False, "reason": "session_closed"}
            if not self.preview and not self.cancel.service_is_ready():
                return {"ok": False, "reason": "motion_executor_unavailable"}
            context = {key: payload[key] for key in context_fields if key in payload}
            result = self.navigation.navigate(payload.get("instruction"), camera_source=payload.get("camera_source", "phone"), **context)
            request_id = result.get("request_id")
            if result.get("accepted"):
                self.motion_owner = owner
                self.request_owners[request_id] = owner
                if len(self.request_owners) > 4096:
                    self.request_owners.popitem(last=False)
            return dict(result, preview=self.preview)
        if operation == "lightnav_query":
            request_id = payload.get("request_id")
            if self.request_owners.get(request_id) != owner:
                if self.shadow:
                    return self.shadow.request(payload)
                return {"ok": False, "error": "request_id_unknown"}
            return self.navigation.query(request_id, quiet=payload.get("quiet") is True)
        if operation == "lightnav_stop":
            if payload.get("close_session") is True:
                self.closed_owners[owner] = None
                if len(self.closed_owners) > 4096:
                    self.closed_owners.popitem(last=False)
            if self.motion_owner != owner:
                if self.shadow and self.shadow.motion_owner == owner:
                    return self.shadow.request(payload)
                if self.motion_owner is None and owner not in self.request_owners.values():
                    return {"ok": False, "cancelled": False, "reason": "session_motion_unknown",
                            "command_outcome_unknown": True}
                return {"ok": True, "cancelled": False, "reason": "no_session_motion"}
            result = self.navigation.stop(payload["reason"])
            if result.get("ok"):
                self.motion_owner = None
            return result
        return {"ok": False, "error": "unknown_operation"}

    def close(self):
        if self.shadow:
            self.shadow.close()
        if not self.preview:
            with self._manual_changed:
                self._manual_closed = True
                self._manual_changed.notify_all()
            self._manual_thread.join(timeout=2.2)
        self.navigation.close()
        if self.owns_archive and self.archive is not None:
            self.archive.close()
