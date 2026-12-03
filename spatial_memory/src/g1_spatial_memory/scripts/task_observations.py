"""Bounded fresh registered-scan transport for workstation surface estimation.

ObservationStream(node, ns).read(after_seq=0, generation=None) returns headers
and packed little-endian float32 XYZ. The HTTP bridge prefixes header names with
X-Spatial-. A read never samples a scan. Maximum cloud size is 90,000 points;
pending and delivered XYZ buffers together are limited to 8 MiB.

Every admitted scan matches cloud/base odometry/health/MemoryPose/lidar odometry
at exactly the same ROS source timestamp. The lidar origin comes from the live
/odometry/primary_lidar pose, avoiding a separately maintained mounting constant.
"""
from collections import deque
import math
import threading
import time
import uuid

import numpy as np

from body_kinematics import transform


def cloud_xyz(message):
    if (message.height != 1 or message.is_bigendian or not 0 <= message.width <= 90000
            or not 12 <= message.point_step <= 128 or message.row_step != message.width * message.point_step
            or len(message.data) != message.row_step):
        raise ValueError("invalid registered cloud layout")
    for index, name in enumerate("xyz"):
        fields = [f for f in message.fields if f.name == name]
        if len(fields) != 1 or fields[0].offset != index * 4 or fields[0].datatype != 7 or fields[0].count != 1:
            raise ValueError("invalid XYZ fields")
    points = np.ndarray((message.width, 3), dtype="<f4", buffer=message.data, strides=(message.point_step, 4)).copy()
    if not np.isfinite(points).all():
        raise ValueError("non-finite registered cloud")
    return points


def pose_values(pose):
    xyz = [pose.position.x, pose.position.y, pose.position.z]
    quat = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    transform(xyz, quat)  # Reuse the production transform's numerical validation.
    return xyz + quat


class ObservationQueue:
    """ROS-independent bounded cursor, matched-stamp join and restart semantics."""
    BUDGET = 8 * 1024 * 1024

    def __init__(self):
        self.lock = threading.RLock()
        self.generation = uuid.uuid4().hex
        self.sequence = 0
        self.pending = {}
        self.ready = deque(maxlen=6)
        self.session = None
        self.last_stamp = 0
        self.source = ""
        self.problem = "waiting_for_sources"

    def reset(self, reason, source=""):
        with self.lock:
            self.pending.clear()
            self.ready.clear()
            self.generation = uuid.uuid4().hex
            self.sequence = self.last_stamp = 0
            self.source = source
            self.problem = reason

    def _trim(self):
        def byte_count():
            return sum(row.get("cloud", np.empty(0)).nbytes for row in self.pending.values()) + sum(len(row[1]) for row in self.ready)
        while len(self.pending) > 12 or byte_count() > self.BUDGET:
            if self.pending:
                del self.pending[min(self.pending)]
            elif self.ready:
                self.ready.popleft()
            else:
                break

    def add(self, stream, stamp_ns, value, receipt=None):
        with self.lock:
            if stream not in ("cloud", "odom", "health", "session", "lidar") or stamp_ns <= 0:
                raise ValueError("invalid observation join input")
            if stream == "session":
                session, _ = value
                if self.session is not None and str(session) != self.session:
                    self.reset("session_changed", self.source)
                self.session = str(session)
            if stamp_ns <= self.last_stamp:
                return
            row = self.pending.setdefault(stamp_ns, {"receipt": time.monotonic() if receipt is None else receipt})
            if stream in row:
                return
            row[stream] = value
            if all(key in row for key in ("cloud", "odom", "health", "session", "lidar")):
                del self.pending[stamp_ns]
                if row["health"] is not True or row["odom"] != row["session"][1]:
                    self.problem = "tracking_or_pose_mismatch"
                    return
                session = str(row["session"][0])
                if session != self.session:
                    return
                self.sequence += 1
                headers = {
                    "Observation-Generation": self.generation, "Observation-Sequence": str(self.sequence),
                    "Observation-Stamp-Ns": str(stamp_ns), "Observation-Source": self.source,
                    "Observation-Points": str(len(row["cloud"])), "Session": session, "Frame": "map",
                    "Sensor-Origin": ",".join(format(v, ".17g") for v in row["lidar"][:3]),
                }
                self.ready.append((headers, row["cloud"].astype("<f4", copy=False).tobytes(), row["receipt"]))
                self.last_stamp = stamp_ns
                self.problem = "ok"
                self.pending = {t: value for t, value in self.pending.items() if t > stamp_ns}
            self._trim()

    def read(self, after_seq=0, generation=None):
        after_seq = int(after_seq)
        if after_seq < 0:
            raise ValueError("invalid observation cursor")
        with self.lock:
            mismatch = generation is not None and generation != self.generation
            if not self.ready or time.monotonic() - self.ready[-1][2] > 1.5:
                return ({"Observation-Generation": self.generation, "Observation-Sequence": str(self.sequence),
                         "Observation-Status": "idle", "Observation-Reason": self.problem if not self.ready else "source_stale",
                         "Observation-Points": "0", "Session": self.session or "0", "Frame": "map"}, b"")
            newest = self.ready[-1]
            status = "ok"
            if mismatch or after_seq > self.sequence:
                chosen, status = newest, "reset"
            elif after_seq == 0:
                chosen = newest
            else:
                available = [row for row in self.ready if int(row[0]["Observation-Sequence"]) > after_seq]
                if not available:
                    return ({**newest[0], "Observation-Status": "idle", "Observation-Points": "0"}, b"")
                chosen = available[0]
                if int(chosen[0]["Observation-Sequence"]) > after_seq + 1:
                    status = "gap"
            return ({**chosen[0], "Observation-Status": status}, chosen[1])


class ObservationStream(ObservationQueue):
    """Attach to the existing bridge Node; no executable or TF publisher needed."""
    def __init__(self, node, ns="/spatial_memory"):
        super().__init__()
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2
        from nav_msgs.msg import Odometry
        from point_lio_enhance.msg import LioInfo
        from g1_spatial_memory.msg import MemoryPose
        self.node = node
        self.topics = {"cloud": "/cloud_registered", "odom": "/Odometry_to_base_link",
                       "health": "/point_lio_enhance/lio_info", "session": ns.rstrip("/") + "/pose",
                       "lidar": "/odometry/primary_lidar"}
        self.endpoints = None
        self.started = node.get_clock().now().nanoseconds
        self.subscriptions = []
        for stream, message in (("cloud", PointCloud2), ("odom", Odometry), ("health", LioInfo),
                                ("session", MemoryPose), ("lidar", Odometry)):
            self.subscriptions.append(node.create_subscription(message, self.topics[stream], self._callback(stream), qos_profile_sensor_data))
        self.timer = node.create_timer(.5, self._discover)
        self._discover()

    def _discover(self):
        sources = {}
        for key, topic in self.topics.items():
            publishers = self.node.get_publishers_info_by_topic(topic)
            if len(publishers) != 1:
                if self.endpoints is not None:
                    self.reset("missing_or_ambiguous_source")
                self.endpoints = None
                return
            p = publishers[0]
            gid = bytes(p.endpoint_gid).hex()
            if not gid or int(gid, 16) == 0 or not p.node_name or not p.node_namespace.startswith("/"):
                if self.endpoints is not None:
                    self.reset("invalid_source_identity")
                self.endpoints = None
                return
            sources[key] = (p.node_namespace, p.node_name, gid)
        if any(sources[k][:2] != sources["cloud"][:2] for k in ("odom", "health", "lidar")):
            if self.endpoints is not None:
                self.reset("different_lio_producers")
            self.endpoints = None
            return
        if sources != self.endpoints:
            self.reset("source_changed", sources["cloud"][2])
            self.endpoints = sources
            self.started = self.node.get_clock().now().nanoseconds

    def _callback(self, stream):
        def receive(message):
            if self.endpoints is None:
                return
            try:
                stamp = int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)
                age = self.node.get_clock().now().nanoseconds - stamp
                if stamp < self.started or not -50_000_000 <= age <= 1_000_000_000 or message.header.frame_id != "map":
                    return
                # Foxy's Python executor passes only the message. Publisher
                # identity is checked through graph GIDs, while exact-stamp
                # accepted-pose/health matching provides the admission gate.
                # Per-message writer handles require the C++ capture path.
                if stream == "cloud":
                    value = cloud_xyz(message)
                elif stream == "health":
                    value = bool(message.tracking_valid)
                elif stream == "session":
                    if not 0 < message.session < 2**64:
                        raise ValueError("invalid_session")
                    value = (str(message.session), pose_values(message.pose))
                else:
                    expected = "g1_base_link" if stream == "odom" else "livox_frame"
                    if message.child_frame_id != expected:
                        raise ValueError("unexpected_odometry_child")
                    value = pose_values(message.pose.pose)
                self.add(stream, stamp, value)
            except (ValueError, TypeError, AttributeError, OverflowError):
                self.problem = "invalid_" + stream
        return receive

    def close(self):
        self.node.destroy_timer(self.timer)
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)
