from __future__ import annotations
import base64
import math
import os
import struct
import threading
import time
from .realsense_color import RgbZmqSubscriber
from .schemas import age_ms
from .phone_navigation import navigation_record_from_message, navigation_observation

# On this aarch64 board, importing OpenCV after rclpy makes libgomp fail with
# "cannot allocate memory in static TLS block" and every phone JPEG encode errors.
try:
    import cv2  # noqa: F401
except ImportError:
    cv2 = None

# Unitree WirelessController masks from the hiking_deploy_g1 robot config.
BUTTONS = {
    "R1": 0b00000001, "L1": 0b00000010, "start": 0b00000100,
    "select": 0b00001000, "R2": 0b00010000, "L2": 0b00100000,
    "F1": 0b01000000, "F2": 0b10000000, "A": 0b000100000000,
    "B": 0b001000000000, "X": 0b010000000000, "Y": 0b100000000000,
    "up": 0b1_0000_0000_0000, "right": 0b10_0000_0000_0000,
    "down": 0b100_0000_0000_0000, "left": 0b1000_0000_0000_0000,
}

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import PointCloud2, Imu, Image, NavSatFix
    from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import String
    from unitree_go.msg import WirelessController
    ROS_AVAILABLE = True
except Exception:
    ROS_AVAILABLE = False
    rclpy = None
    SingleThreadedExecutor = None
    Node = object
    PointCloud2 = Imu = Image = NavSatFix = WirelessController = String = None
    qos_profile_sensor_data = 10
    QoSProfile = HistoryPolicy = ReliabilityPolicy = None


def _stamp_ns(msg) -> int:
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


def _finite_number(value):
    number = float(value)
    return number if math.isfinite(number) else None


def gps_record_from_message(msg, topic: str) -> dict:
    now = time.monotonic_ns()
    latitude, longitude, altitude = (_finite_number(v) for v in (msg.latitude, msg.longitude, msg.altitude))
    status, service = int(msg.status.status), int(msg.status.service)
    has_fix = (status >= 0 and latitude is not None and longitude is not None
               and -90 <= latitude <= 90 and -180 <= longitude <= 180)
    return {
        "topic": topic, "sensor": "phone_gps", "frame_id": str(msg.header.frame_id),
        "header": {"frame_id": str(msg.header.frame_id),
                   "stamp": {"sec": int(msg.header.stamp.sec), "nanosec": int(msg.header.stamp.nanosec)}},
        "stamp_ns": _stamp_ns(msg), "receive_time_ns": now, "age_ms": age_ms(now),
        "status": {"status": status, "service": service},
        "status_name": {-1: "NO_FIX", 0: "FIX", 1: "SBAS_FIX", 2: "GBAS_FIX"}.get(status, "UNKNOWN"),
        "service_names": [name for bit, name in ((1, "GPS"), (2, "GLONASS"), (4, "COMPASS"), (8, "GALILEO")) if service & bit],
        "has_fix": has_fix, "coordinate_system": "WGS84",
        "latitude": latitude if has_fix else None, "longitude": longitude if has_fix else None,
        "altitude": altitude if has_fix else None, "altitude_unit": "m",
        "position_covariance": [_finite_number(v) for v in msg.position_covariance],
        "position_covariance_type": int(msg.position_covariance_type),
    }


def gps_observation(record, topic: str, freshness_ms: float) -> dict:
    result = {"ok": False, "available": record is not None, "sensor": "phone_gps", "topic": topic,
              "has_fix": False, "fresh": False, "freshness_limit_ms": freshness_ms,
              "latitude": None, "longitude": None, "altitude": None}
    if record is None:
        result["error"] = "No GPS message received"
        return result
    result.update(record)
    result["age_ms"] = age_ms(record["receive_time_ns"])
    stamp = record["stamp_ns"]
    delta_ms = None if stamp <= 0 else (time.time_ns() - stamp) / 1e6
    timestamp_valid = delta_ms is not None and delta_ms >= -1000.0
    result["fix_age_ms"] = None if delta_ms is None else max(0.0, delta_ms)
    result["timestamp_valid"] = timestamp_valid
    source_fresh = timestamp_valid and result["fix_age_ms"] <= freshness_ms
    result["fresh"] = result["age_ms"] <= freshness_ms and (source_fresh or not record["has_fix"])
    result["ok"] = record["has_fix"] and result["fresh"]
    if not result["ok"]:
        if record["status"]["status"] < 0:
            result["error"] = "GPS has no fix"
        elif not record["has_fix"]:
            result["error"] = "Invalid GPS coordinates"
        elif not timestamp_valid:
            result["error"] = "Invalid GPS fix timestamp"
        else:
            result["error"] = "GPS fix is stale"
        result.update(latitude=None, longitude=None, altitude=None)
    return result


def _pocket3_image_observation(record, sensor_key: str, topic: str, freshness_ms: float, has_jpeg: bool) -> dict:
    """Validate both the local cache age and the original ROS image timestamp."""
    result = {"ok": False, "available": record is not None, "fresh": False,
              "sensor": sensor_key, "topic": topic, "device": "dji_osmo_pocket_3",
              "freshness_limit_ms": freshness_ms, "source_age_ms": None, "timestamp_valid": False}
    if record is None:
        result["error"] = "No Pocket 3 frame received"
        return result
    result.update(record)
    result["age_ms"] = age_ms(record["receive_time_ns"])
    stamp = int(record.get("stamp_ns") or 0)
    delta_ms = None if stamp <= 0 else (time.time_ns() - stamp) / 1e6
    result["source_age_ms"] = None if delta_ms is None else max(0.0, delta_ms)
    result["timestamp_valid"] = delta_ms is not None and delta_ms >= -1000.0
    result["fresh"] = ("error" not in record and has_jpeg and result["timestamp_valid"]
                       and result["age_ms"] <= freshness_ms and result["source_age_ms"] <= freshness_ms)
    result["ok"] = result["fresh"]
    if not result["ok"] and "error" not in record:
        if not result["timestamp_valid"]:
            result["error"] = "Invalid Pocket 3 image timestamp"
        elif not has_jpeg:
            result["error"] = "Pocket 3 image is unavailable"
        else:
            result["error"] = "Pocket 3 image is stale"
    return result


def _pocket4_image_observation(record, sensor_key: str, topic: str, freshness_ms: float, has_jpeg: bool) -> dict:
    """Pocket 4 frames: both the bridge cache age and the source stamp must be fresh."""
    result = _pocket3_image_observation(record, sensor_key, topic, freshness_ms, has_jpeg)
    result["device"] = "dji_osmo_pocket_4"
    if "error" in result:
        result["error"] = result["error"].replace("Pocket 3", "Pocket 4")
    return result


def _cloud_values(msg, max_points: int = 256):
    fields = list(msg.fields)
    names = [field.name for field in fields]
    by_name = {field.name: field for field in fields}
    if not all(axis in by_name for axis in ("x", "y", "z")):
        return names, [], None
    specs = {}
    for axis in ("x", "y", "z"):
        field = by_name[axis]
        if field.datatype == 7:
            specs[axis] = ("f", 4, field.offset)
        elif field.datatype == 8:
            specs[axis] = ("d", 8, field.offset)
        else:
            return names, [], None
    count = int(msg.width) * int(msg.height)
    if count <= 0 or msg.point_step <= 0:
        return names, [], None
    stride = max(1, int(math.ceil(count / float(max_points))))
    endian = ">" if bool(msg.is_bigendian) else "<"
    blob = memoryview(msg.data)
    points = []
    for index in range(0, count, stride):
        row, col = divmod(index, int(msg.width))
        base = row * int(msg.row_step) + col * int(msg.point_step)
        values = []
        for axis in ("x", "y", "z"):
            fmt, size, offset = specs[axis]
            if offset + size > int(msg.point_step) or base + offset + size > len(blob):
                values = []
                break
            values.append(float(struct.unpack_from(endian + fmt, blob, base + offset)[0]))
        if len(values) == 3 and all(math.isfinite(v) for v in values):
            points.append(values)
    if not points:
        return names, [], None
    mins = [min(p[i] for p in points) for i in range(3)]
    maxs = [max(p[i] for p in points) for i in range(3)]
    bounds = {"min_x": mins[0], "max_x": maxs[0], "min_y": mins[1], "max_y": maxs[1], "min_z": mins[2], "max_z": maxs[2]}
    return names, points, bounds


def rgb_array_from_image(width: int, height: int, encoding: str, step: int, data: bytes):
    """Return an HxWx3 uint8 RGB array from a sensor_msgs/Image payload."""
    import numpy as np
    if width <= 0 or height <= 0 or step <= 0:
        raise ValueError("invalid color image dimensions")
    enc = encoding.lower()
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(enc)
    if channels is None:
        raise ValueError(f"unsupported color encoding: {encoding}")
    if step < width * channels:
        raise ValueError("color image step is smaller than one row")
    raw = np.frombuffer(data, dtype=np.uint8)
    need = height * step
    if raw.size < need:
        raise ValueError("color image buffer is shorter than the header")
    pixels = raw[:need].reshape(height, step)[:, : width * channels].reshape(height, width, channels)
    if enc == "rgb8":
        rgb = pixels
    elif enc == "bgr8":
        rgb = pixels[:, :, ::-1]
    elif enc == "rgba8":
        rgb = pixels[:, :, :3]
    elif enc == "bgra8":
        rgb = pixels[:, :, [2, 1, 0]]
    else:
        rgb = np.repeat(pixels, 3, axis=2)
    return np.ascontiguousarray(rgb)


def downsample_rgb(rgb, max_width: int):
    """Shrink an image with integer strides before a final resize.

    The stride view is made contiguous only after it is smaller, so a 720p
    frame is not copied at full resolution.
    """
    import numpy as np
    image = rgb
    height, width = int(image.shape[0]), int(image.shape[1])
    if max_width > 0 and width > max_width:
        stride = max(1, int(width // max_width))
        if stride > 1:
            image = image[::stride, ::stride]
            height, width = int(image.shape[0]), int(image.shape[1])
    if not image.flags.c_contiguous:
        image = np.ascontiguousarray(image)
    return image, width, height


def encode_rgb_jpeg(rgb, max_width: int, quality: int) -> tuple[bytes, int, int]:
    import cv2
    image, width, height = downsample_rgb(rgb, max_width)
    if max_width > 0 and width > max_width:
        new_width = max_width
        new_height = max(1, int(round(height * (max_width / float(width)))))
        image = cv2.resize(image, (new_width, new_height), interpolation=cv2.INTER_AREA)
        height, width = new_height, new_width
    quality = min(95, max(1, int(quality)))
    ok, encoded = cv2.imencode(".jpg", image[:, :, ::-1], [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    if not ok:
        raise ValueError("JPEG encode failed")
    return encoded.tobytes(), width, height


def jpeg_from_ros_image(width: int, height: int, encoding: str, step: int, data, max_width: int, quality: int) -> tuple[bytes, int, int]:
    """Encode a sensor_msgs/Image payload without channel-swapping the full frame."""
    import numpy as np
    if width <= 0 or height <= 0 or step <= 0:
        raise ValueError("invalid color image dimensions")
    enc = encoding.lower()
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(enc)
    if channels is None:
        raise ValueError(f"unsupported color encoding: {encoding}")
    if step < width * channels:
        raise ValueError("color image step is smaller than one row")
    raw = np.frombuffer(data, dtype=np.uint8)
    need = height * step
    if raw.size < need:
        raise ValueError("color image buffer is shorter than the header")
    pixels = raw[:need].reshape(height, step)[:, : width * channels].reshape(height, width, channels)
    bgr = enc in {"bgr8", "bgra8", "mono8"}
    if enc in {"rgba8", "bgra8"}:
        pixels = pixels[:, :, :3]
    elif enc == "mono8":
        pixels = np.repeat(pixels, 3, axis=2)
    image, _, _ = downsample_rgb(pixels, max_width)
    if not bgr:
        image = np.ascontiguousarray(image[:, :, ::-1])
    return _encode_bgr_jpeg(image, max_width, quality)


def _encode_bgr_jpeg(image, max_width: int, quality: int) -> tuple[bytes, int, int]:
    import cv2
    import numpy as np
    if not image.flags.c_contiguous:
        image = np.ascontiguousarray(image)
    height, width = int(image.shape[0]), int(image.shape[1])
    if max_width > 0 and width > max_width:
        new_width = max_width
        new_height = max(1, int(round(height * (max_width / float(width)))))
        image = cv2.resize(image, (new_width, new_height), interpolation=cv2.INTER_AREA)
        height, width = new_height, new_width
    quality = min(95, max(1, int(quality)))
    ok, encoded = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    if not ok:
        raise ValueError("JPEG encode failed")
    return encoded.tobytes(), width, height


class RosSensorNode(Node if ROS_AVAILABLE else object):
    def __init__(self, cloud_topic: str, imu_topic: str, joystick_topic: str, color_topic: str = "/sensors/realsense/color/image_raw", color_max_width: int = 640, color_jpeg_quality: int = 80, phone_topic: str = "/sensors/phone/image_raw", phone_freshness_ms: float = 2500.0, color_zmq_addr: str = "tcp://127.0.0.1:5558", phone_image_hd_topic: str = "/sensors/phone/image_hd_raw", phone_image_hd_max_width: int = 0, phone_image_hd_jpeg_quality: int = 95, phone_image_hd_freshness_ms: float = 2500.0, phone_gps_topic: str = "/sensors/phone/gps/fix", phone_gps_freshness_ms: float = 5000.0, phone_navigation_topic: str = "/sensors/phone/navigation", phone_navigation_freshness_ms: float = 5000.0, pocket3_image_topic: str = "/sensors/pocket3/image_low_raw", pocket3_image_max_width: int = 0, pocket3_image_jpeg_quality: int = 90, pocket3_image_freshness_ms: float = 2500.0, pocket3_image_hd_topic: str = "/sensors/pocket3/image_hd_raw", pocket3_image_hd_max_width: int = 0, pocket3_image_hd_jpeg_quality: int = 95, pocket3_image_hd_freshness_ms: float = 2500.0, pocket4_image_topic: str = "/sensors/pocket4/image_low_raw", pocket4_image_jpeg_quality: int = 85, pocket4_image_freshness_ms: float = 2500.0, pocket4_image_hd_topic: str = "/sensors/pocket4/image_hd_raw", pocket4_image_hd_jpeg_quality: int = 90, pocket4_image_hd_freshness_ms: float = 3000.0):
        if not ROS_AVAILABLE:
            raise RuntimeError("ROS2 dependencies unavailable; source the hiking_deploy_g1 ROS setup first")
        super().__init__("vln_sensor_bridge")
        self.cloud_topic, self.imu_topic, self.joystick_topic = cloud_topic, imu_topic, joystick_topic
        self.color_topic = color_topic
        self.phone_topic = phone_topic
        self.phone_freshness_ms = phone_freshness_ms
        self.phone_image_hd_topic = phone_image_hd_topic
        self.phone_image_hd_max_width = phone_image_hd_max_width
        self.phone_image_hd_jpeg_quality = phone_image_hd_jpeg_quality
        self.phone_image_hd_freshness_ms = phone_image_hd_freshness_ms
        self.phone_gps_topic = phone_gps_topic
        self.phone_gps_freshness_ms = phone_gps_freshness_ms
        self.phone_navigation_topic = phone_navigation_topic
        self.phone_navigation_freshness_ms = phone_navigation_freshness_ms
        self.pocket3_image_topic = pocket3_image_topic
        self.pocket3_image_max_width = pocket3_image_max_width
        self.pocket3_image_jpeg_quality = pocket3_image_jpeg_quality
        self.pocket3_image_freshness_ms = pocket3_image_freshness_ms
        self.pocket3_image_hd_topic = pocket3_image_hd_topic
        self.pocket3_image_hd_max_width = pocket3_image_hd_max_width
        self.pocket3_image_hd_jpeg_quality = pocket3_image_hd_jpeg_quality
        self.pocket3_image_hd_freshness_ms = pocket3_image_hd_freshness_ms
        self.pocket4_image_topic = pocket4_image_topic
        self.pocket4_image_jpeg_quality = pocket4_image_jpeg_quality
        self.pocket4_image_freshness_ms = pocket4_image_freshness_ms
        self.pocket4_image_hd_topic = pocket4_image_hd_topic
        self.pocket4_image_hd_jpeg_quality = pocket4_image_hd_jpeg_quality
        self.pocket4_image_hd_freshness_ms = pocket4_image_hd_freshness_ms
        self.color_max_width = color_max_width
        self.color_jpeg_quality = color_jpeg_quality
        self._lock = threading.Lock()
        self._control_lock = threading.RLock()
        self._direct_control = None
        self._color_jpeg: bytes | None = None
        self._phone_jpeg: bytes | None = None
        self._phone_hd_jpeg: bytes | None = None
        self._pocket3_jpeg: bytes | None = None
        self._pocket3_hd_jpeg: bytes | None = None
        self._pocket4_jpeg: bytes | None = None
        self._pocket4_hd_jpeg: bytes | None = None
        self._sensors = {"livox_cloud": None, "livox_imu": None, "joystick": None, "realsense_color": None, "phone_image": None, "phone_image_hd": None, "phone_gps": None, "phone_navigation": None, "pocket3_image": None, "pocket3_image_hd": None, "pocket4_image": None, "pocket4_image_hd": None}
        # Existing phone deployments publish BEST_EFFORT; the Codex profile
        # publishes RELIABLE. A BEST_EFFORT reader matches both, whereas a
        # RELIABLE reader never receives images from the former. Keep only the
        # latest frame; existing freshness limits still decide usability.
        phone_image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT)
        # Keep the established Pocket subscription policy unchanged.
        camera_image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE)
        self._subscriptions = [
            self.create_subscription(PointCloud2, cloud_topic, self._cloud_cb, qos_profile_sensor_data),
            self.create_subscription(Imu, imu_topic, self._imu_cb, qos_profile_sensor_data),
            self.create_subscription(WirelessController, joystick_topic, self._joy_cb, 10),
            self.create_subscription(Image, color_topic, self._color_cb, qos_profile_sensor_data),
            self.create_subscription(Image, phone_topic, self._phone_cb, phone_image_qos),
            self.create_subscription(Image, phone_image_hd_topic, self._phone_hd_cb, phone_image_qos),
            self.create_subscription(Image, pocket3_image_topic, self._pocket3_cb, camera_image_qos),
            self.create_subscription(Image, pocket3_image_hd_topic, self._pocket3_hd_cb, camera_image_qos),
            self.create_subscription(Image, pocket4_image_topic, self._pocket4_cb, camera_image_qos),
            self.create_subscription(Image, pocket4_image_hd_topic, self._pocket4_hd_cb, camera_image_qos),
            self.create_subscription(NavSatFix, phone_gps_topic, self._gps_cb, qos_profile_sensor_data),
            self.create_subscription(String, phone_navigation_topic, self._phone_navigation_cb, 10),
        ]
        self._gate = None
        self._stick_lock_fd = None
        self._output_lock_fd = None
        if os.getenv("VLN_MOTION_BACKEND", "lidar") == "direct":
            from .vln_stick import StickGate, claim_stick_publisher
            from .output_ownership import claim_output
            self.command_topic = os.getenv("VLN_COMMAND_TOPIC", "/vln/command")
            self.stick_topic = os.getenv("VLN_STICK_TOPIC", "/vln/stick")
            self._command_seq = 0
            self._output_lock_fd = claim_output()
            try:
                self._stick_lock_fd = claim_stick_publisher()
                self._command_pub = self.create_publisher(String, self.command_topic, 10)
                self._stick_pub = self.create_publisher(WirelessController, self.stick_topic, 10)
                self._subscriptions.append(self.create_subscription(String, self.command_topic, self._command_cb, 10))
                self._gate = StickGate(self._publish_stick, period_s=0.02)
                from .direct_control import DirectControl
                self._direct_control = DirectControl(
                    self.apply_vln, self._stop_vln_output, self._gate.status,
                    lock=self._control_lock)
                self._gate.start()
            except Exception:
                if self._stick_lock_fd is not None:
                    os.close(self._stick_lock_fd)
                self._stick_lock_fd = None
                os.close(self._output_lock_fd)
                self._output_lock_fd = None
                raise
        self._rgb = RgbZmqSubscriber(color_zmq_addr)

    def _cloud_cb(self, msg):
        now = time.monotonic_ns()
        names, points, bounds = _cloud_values(msg)
        record = {"topic": self.cloud_topic, "frame_id": msg.header.frame_id, "stamp_ns": _stamp_ns(msg),
                  "receive_time_ns": now, "point_count": int(msg.width) * int(msg.height), "fields": names,
                  "sample_bounds_xyz_m": bounds, "sample_xyz_m": points, "age_ms": age_ms(now)}
        with self._lock:
            self._sensors["livox_cloud"] = record

    def _imu_cb(self, msg):
        now = time.monotonic_ns()
        record = {"topic": self.imu_topic, "frame_id": msg.header.frame_id, "stamp_ns": _stamp_ns(msg),
                  "receive_time_ns": now,
                  "linear_acceleration_m_s2": [float(msg.linear_acceleration.x), float(msg.linear_acceleration.y), float(msg.linear_acceleration.z)],
                  "angular_velocity_rad_s": [float(msg.angular_velocity.x), float(msg.angular_velocity.y), float(msg.angular_velocity.z)],
                  "orientation_xyzw": [float(msg.orientation.x), float(msg.orientation.y), float(msg.orientation.z), float(msg.orientation.w)],
                  "age_ms": age_ms(now)}
        with self._lock:
            self._sensors["livox_imu"] = record

    def _joy_cb(self, msg):
        now = time.monotonic_ns()
        mask = int(msg.keys)
        record = {"topic": self.joystick_topic, "receive_time_ns": now,
                  "axes": {"lx": float(msg.lx), "ly": float(msg.ly), "rx": float(msg.rx), "ry": float(msg.ry)},
                  "buttons_mask": mask, "pressed": [name for name, bit in BUTTONS.items() if mask & bit],
                  "age_ms": age_ms(now)}
        with self._lock:
            self._sensors["joystick"] = record
        if self._direct_control is not None:
            from .vln_stick import remote_blocks
            self._direct_control.set_manual(remote_blocks(record))

    def _gps_cb(self, msg):
        record = gps_record_from_message(msg, self.phone_gps_topic)
        with self._lock:
            self._sensors["phone_gps"] = record

    def gps_fix(self):
        with self._lock:
            item = self._sensors.get("phone_gps")
            record = None if item is None else dict(item)
        return gps_observation(record, self.phone_gps_topic, self.phone_gps_freshness_ms)

    def _phone_navigation_cb(self, msg):
        record = navigation_record_from_message(msg, self.phone_navigation_topic)
        with self._lock:
            self._sensors["phone_navigation"] = record

    def phone_navigation(self):
        with self._lock:
            record = self._sensors.get("phone_navigation")
        return navigation_observation(record, self.phone_navigation_topic, self.phone_navigation_freshness_ms)

    def _store_image(self, sensor_key: str, topic: str, jpeg_attr: str, msg, max_width=None, quality=None):
        now = time.monotonic_ns()
        pocket3 = sensor_key in {"pocket3_image", "pocket3_image_hd", "pocket4_image", "pocket4_image_hd"}
        try:
            jpeg, jpeg_width, jpeg_height = jpeg_from_ros_image(
                int(msg.width), int(msg.height), str(msg.encoding), int(msg.step), msg.data,
                self.color_max_width if max_width is None else max_width,
                self.color_jpeg_quality if quality is None else quality)
            record = {"topic": topic, "frame_id": msg.header.frame_id, "stamp_ns": _stamp_ns(msg),
                      "receive_time_ns": now, "width": int(msg.width), "height": int(msg.height),
                      "encoding": str(msg.encoding), "jpeg_width": jpeg_width, "jpeg_height": jpeg_height,
                      "age_ms": age_ms(now)}
            if pocket3:
                record["device"] = "dji_osmo_pocket_4" if sensor_key.startswith("pocket4") else "dji_osmo_pocket_3"
                record["header"] = {"frame_id": str(msg.header.frame_id),
                                    "stamp": {"sec": int(msg.header.stamp.sec), "nanosec": int(msg.header.stamp.nanosec)}}
        except Exception as exc:
            with self._lock:
                if pocket3 or getattr(self, jpeg_attr) is None:
                    self._sensors[sensor_key] = {"topic": topic, "receive_time_ns": now, "age_ms": age_ms(now), "error": str(exc)}
                if pocket3:
                    setattr(self, jpeg_attr, None)
            return
        with self._lock:
            self._sensors[sensor_key] = record
            setattr(self, jpeg_attr, jpeg)

    def _color_cb(self, msg):
        self._store_image("realsense_color", self.color_topic, "_color_jpeg", msg)

    def _phone_cb(self, msg):
        self._store_image("phone_image", self.phone_topic, "_phone_jpeg", msg)

    def _phone_hd_cb(self, msg):
        self._store_image(
            "phone_image_hd", self.phone_image_hd_topic, "_phone_hd_jpeg", msg,
            max_width=self.phone_image_hd_max_width, quality=self.phone_image_hd_jpeg_quality)

    def _pocket3_cb(self, msg):
        self._store_image(
            "pocket3_image", self.pocket3_image_topic, "_pocket3_jpeg", msg,
            max_width=self.pocket3_image_max_width, quality=self.pocket3_image_jpeg_quality)

    def _pocket3_hd_cb(self, msg):
        self._store_image(
            "pocket3_image_hd", self.pocket3_image_hd_topic, "_pocket3_hd_jpeg", msg,
            max_width=self.pocket3_image_hd_max_width, quality=self.pocket3_image_hd_jpeg_quality)

    def _pocket4_cb(self, msg):
        self._store_image("pocket4_image", self.pocket4_image_topic, "_pocket4_jpeg", msg,
                          max_width=0, quality=self.pocket4_image_jpeg_quality)

    def _pocket4_hd_cb(self, msg):
        self._store_image("pocket4_image_hd", self.pocket4_image_hd_topic, "_pocket4_hd_jpeg", msg,
                          max_width=0, quality=self.pocket4_image_hd_jpeg_quality)

    def _image_frame(self, sensor_key: str, topic: str, jpeg_attr: str, freshness_ms: float):
        now = time.monotonic_ns()
        with self._lock:
            item = self._sensors.get(sensor_key)
            jpeg = getattr(self, jpeg_attr)
            record = None if item is None else dict(item)
        if record is None:
            return {"ok": False, "sensor": sensor_key, "topic": topic, "error": "No color frame received", "receive_time_ns": now}
        record["age_ms"] = age_ms(record["receive_time_ns"])
        fresh = "error" not in record and record["age_ms"] <= freshness_ms and jpeg is not None
        record["ok"] = fresh
        record["sensor"] = sensor_key
        record["freshness_limit_ms"] = freshness_ms
        if fresh:
            record["jpeg_base64"] = base64.b64encode(jpeg).decode("ascii")
            record["mime_type"] = "image/jpeg"
        elif "error" not in record:
            record["error"] = "color frame is stale"
        return record

    def _zmq_color_frame(self, freshness_ms: float):
        latest = None if self._rgb is None else self._rgb.latest_rgb()
        if latest is None:
            return None
        record, rgb = latest
        import numpy as np
        try:
            bgr = np.ascontiguousarray(rgb[:, :, ::-1])
            jpeg, jpeg_width, jpeg_height = _encode_bgr_jpeg(bgr, self.color_max_width, self.color_jpeg_quality)
        except Exception as exc:
            failed = dict(record)
            failed.update({"ok": False, "sensor": "realsense_color", "error": str(exc), "freshness_limit_ms": freshness_ms})
            return failed
        fresh = "error" not in record and record["age_ms"] <= freshness_ms
        out = dict(record)
        out.update({
            "ok": fresh,
            "sensor": "realsense_color",
            "jpeg_width": jpeg_width,
            "jpeg_height": jpeg_height,
            "freshness_limit_ms": freshness_ms,
        })
        if fresh:
            out["jpeg_base64"] = base64.b64encode(jpeg).decode("ascii")
            out["mime_type"] = "image/jpeg"
        else:
            out["error"] = "color frame is stale"
        return out

    def color_frame(self):
        ros_frame = self._image_frame("realsense_color", self.color_topic, "_color_jpeg", 500.0)
        zmq_frame = self._zmq_color_frame(500.0)
        if zmq_frame is None:
            return ros_frame
        if ros_frame.get("ok") and int(ros_frame.get("receive_time_ns") or 0) > int(zmq_frame.get("receive_time_ns") or 0):
            return ros_frame
        if not zmq_frame.get("ok") and ros_frame.get("ok"):
            return ros_frame
        return zmq_frame

    def phone_frame(self):
        return self._image_frame("phone_image", self.phone_topic, "_phone_jpeg", self.phone_freshness_ms)

    def phone_hd_frame(self):
        return self._image_frame("phone_image_hd", self.phone_image_hd_topic, "_phone_hd_jpeg", self.phone_image_hd_freshness_ms)

    def _pocket3_image_frame(self, sensor_key: str, topic: str, jpeg_attr: str, freshness_ms: float):
        with self._lock:
            item = self._sensors.get(sensor_key)
            jpeg = getattr(self, jpeg_attr)
            record = None if item is None else dict(item)
        result = _pocket3_image_observation(record, sensor_key, topic, freshness_ms, jpeg is not None)
        if result["ok"]:
            result["jpeg_base64"] = base64.b64encode(jpeg).decode("ascii")
            result["mime_type"] = "image/jpeg"
        return result

    def pocket3_frame(self):
        return self._pocket3_image_frame("pocket3_image", self.pocket3_image_topic, "_pocket3_jpeg", self.pocket3_image_freshness_ms)

    def pocket3_hd_frame(self):
        return self._pocket3_image_frame("pocket3_image_hd", self.pocket3_image_hd_topic, "_pocket3_hd_jpeg", self.pocket3_image_hd_freshness_ms)

    def _pocket4_image_frame(self, sensor_key: str, topic: str, jpeg_attr: str, freshness_ms: float):
        with self._lock:
            item = self._sensors.get(sensor_key)
            jpeg = getattr(self, jpeg_attr)
            record = None if item is None else dict(item)
        result = _pocket4_image_observation(record, sensor_key, topic, freshness_ms, jpeg is not None)
        if result["ok"]:
            result["jpeg_base64"] = base64.b64encode(jpeg).decode("ascii")
            result["mime_type"] = "image/jpeg"
        return result

    def pocket4_frame(self):
        return self._pocket4_image_frame("pocket4_image", self.pocket4_image_topic, "_pocket4_jpeg",
                                         self.pocket4_image_freshness_ms)

    def pocket4_hd_frame(self):
        return self._pocket4_image_frame("pocket4_image_hd", self.pocket4_image_hd_topic, "_pocket4_hd_jpeg",
                                         self.pocket4_image_hd_freshness_ms)

    def snapshot(self):
        now = time.monotonic_ns()
        with self._lock:
            data = {name: None if item is None else dict(item) for name, item in self._sensors.items()}
            pocket3_cached = getattr(self, "_pocket3_jpeg", None) is not None
            pocket3_hd_cached = getattr(self, "_pocket3_hd_jpeg", None) is not None
            pocket4_cached = getattr(self, "_pocket4_jpeg", None) is not None
            pocket4_hd_cached = getattr(self, "_pocket4_hd_jpeg", None) is not None
        data["phone_gps"] = gps_observation(data.get("phone_gps"), self.phone_gps_topic, self.phone_gps_freshness_ms)
        if "phone_navigation" in data:
            data["phone_navigation"] = navigation_observation(data["phone_navigation"], self.phone_navigation_topic, self.phone_navigation_freshness_ms)
        zmq_color = None if self._rgb is None else self._rgb.meta()
        current = data.get("realsense_color")
        if zmq_color is not None and (current is None or int(zmq_color["receive_time_ns"]) >= int(current.get("receive_time_ns") or 0)):
            data["realsense_color"] = zmq_color
        for item in data.values():
            if item is not None and "receive_time_ns" in item:
                item["age_ms"] = age_ms(item["receive_time_ns"])
        if "pocket3_image" in data:
            data["pocket3_image"] = _pocket3_image_observation(
                data["pocket3_image"], "pocket3_image", self.pocket3_image_topic,
                self.pocket3_image_freshness_ms, pocket3_cached)
        if "pocket3_image_hd" in data:
            data["pocket3_image_hd"] = _pocket3_image_observation(
                data["pocket3_image_hd"], "pocket3_image_hd", self.pocket3_image_hd_topic,
                self.pocket3_image_hd_freshness_ms, pocket3_hd_cached)
        for key, topic, freshness, cached in (
                ("pocket4_image", getattr(self, "pocket4_image_topic", ""), getattr(self, "pocket4_image_freshness_ms", 2500.0), pocket4_cached),
                ("pocket4_image_hd", getattr(self, "pocket4_image_hd_topic", ""), getattr(self, "pocket4_image_hd_freshness_ms", 3000.0), pocket4_hd_cached)):
            if key in data:
                data[key] = _pocket4_image_observation(data[key], key, topic, freshness, cached)
        return {"ok": True, "receive_time_ns": now, "sensors": data}

    def _publish_stick(self, lx, ly, rx):
        """Controller-facing sample: joystick axes only, no duration."""
        with self._control_lock:
            # The gate may have sampled immediately before a concurrent stop.
            # Read its latest latch while serialized with takeover and dispatch.
            if any((lx, ly, rx)) and self._gate is not None:
                current = self._gate.status()
                lx, ly, rx = current["lx"], current["ly"], current["rx"]
            if self._direct_control is not None and self._direct_control.manual:
                lx = ly = rx = 0.0
            message = WirelessController()
            message.lx = float(lx)
            message.ly = float(ly)
            message.rx = float(rx)
            message.ry = 0.0
            message.keys = 0
            self._stick_pub.publish(message)

    def _command_cb(self, msg):
        with self._control_lock:
            if self._direct_control is None or not self._direct_control.manual:
                self._gate.handle_text(msg.data)

    def _publish_command(self, lx, ly, rx, duration_s) -> str:
        from .vln_stick import command_json
        self._command_seq = max(self._command_seq, self._gate.status()["seq"]) + 1
        body = command_json(self._command_seq, lx, ly, rx, duration_s)
        message = String()
        message.data = body
        self._gate.handle_text(body)
        self._command_pub.publish(message)
        return body

    def apply_vln(self, payload: dict, duration_min=1.0, duration_max=60.0) -> dict:
        if self._gate is None:
            return {"ok": False, "accepted": False, "error": "direct_control_disabled"}
        from .vln_stick import accept_step
        sensors = self.snapshot()["sensors"]
        visual = sensors.get("phone_image")
        pocket = sensors.get("pocket3_image")
        if isinstance(pocket, dict) and pocket.get("ok") and pocket.get("fresh"):
            # Pocket observations already check both reception and source age.
            if not isinstance(visual, dict) or "error" in visual or pocket["age_ms"] < visual.get("age_ms", float("inf")):
                visual = pocket
        phone_limit = max(self.phone_freshness_ms, float(os.getenv("VLN_STEP_PHONE_FRESHNESS_MS", "12000")))
        color_limit = max(500.0, float(os.getenv("VLN_STEP_COLOR_FRESHNESS_MS", os.getenv("VLN_STEP_PHONE_FRESHNESS_MS", "12000"))))
        result = accept_step(
            payload.get("lx"), payload.get("ly"), payload.get("rx"), payload.get("duration_s"),
            sensors.get("joystick"), visual, sensors.get("livox_cloud"),
            phone_limit, color=sensors.get("realsense_color"), color_limit_ms=color_limit,
            duration_min=duration_min, duration_max=duration_max,
        )
        if not result.get("ok"):
            return result
        self._publish_command(result["lx"], result["ly"], result["rx"], result["duration_s"])
        result["deadline_monotonic_s"] = self._gate.status()["deadline_monotonic_s"]
        result["command_topic"] = self.command_topic
        result["stick_topic"] = self.stick_topic
        return result

    def _stop_vln_output(self) -> dict:
        if self._gate is None:
            return {"ok": False, "error": "direct_control_disabled"}
        self._publish_command(0.0, 0.0, 0.0, 0.0)
        self._publish_stick(0.0, 0.0, 0.0)
        return {"ok": True, "accepted": False, "stopped": True, "command_topic": self.command_topic, "stick_topic": self.stick_topic}

    def stop_vln(self) -> dict:
        if self._direct_control is None:
            return {"ok": False, "error": "direct_control_disabled"}
        return self._direct_control.interrupt()

    def legacy_step(self, payload):
        if self._direct_control is None:
            return {"ok": False, "accepted": False, "error": "direct_control_disabled"}
        with self._control_lock:
            if self._direct_control.state().get("active_request_id"):
                return {"ok": False, "accepted": False, "error": "owner_conflict"}
            return self.apply_vln(payload)

    def direct_request(self, payload):
        if self._direct_control is None:
            return {"ok": False, "accepted": False, "error": "direct_control_disabled"}
        handlers = {"direct_step": self._direct_control.submit,
                    "direct_query": self._direct_control.query,
                    "direct_cancel": self._direct_control.cancel}
        return handlers[payload["op"]](payload)

    def vln_status(self) -> dict:
        if self._gate is None:
            return {"ok": False, "error": "direct_control_disabled"}
        status = self._direct_control.state()
        status.update({"ok": True, "command_topic": self.command_topic, "stick_topic": self.stick_topic})
        return status

    def shutdown_gate(self) -> None:
        if self._gate is None:
            self._rgb.close()
            return
        self._gate.close()
        self._gate.join(timeout=1.0)
        try:
            self._publish_stick(0.0, 0.0, 0.0)
        except Exception:
            pass
        publisher = getattr(self, "_stick_pub", None)
        if publisher is not None:
            self.destroy_publisher(publisher)
            self._stick_pub = None
        fd = getattr(self, "_stick_lock_fd", None)
        if fd is not None:
            os.close(fd)
            self._stick_lock_fd = None
        output_fd = getattr(self, "_output_lock_fd", None)
        if output_fd is not None:
            os.close(output_fd)
            self._output_lock_fd = None
        if self._rgb is not None:
            self._rgb.close()
