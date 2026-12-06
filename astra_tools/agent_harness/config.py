from __future__ import annotations
import os
from dataclasses import dataclass


# Bridge operation: (public observation source, cached frame accessor).
RGB_FRAME_SOURCES = {
    "phone_image": ("phone", "phone_frame"),
    "insta360_image": ("insta360", "insta360_frame"),
    "insta360_video_frame": ("insta360_video", "insta360_video_frame"),
    "phone_image_hd": ("phone_hd", "phone_hd_frame"),
    "realsense_color": ("color", "color_frame"),
    "pocket3_image": ("pocket3", "pocket3_frame"),
    "pocket3_image_hd": ("pocket3_hd", "pocket3_hd_frame"),
    "pocket4_image": ("pocket4", "pocket4_frame"),
    "pocket4_image_hd": ("pocket4_hd", "pocket4_hd_frame"),
}
RGB_CAMERA_OPERATIONS = {source: operation for operation, (source, _) in RGB_FRAME_SOURCES.items()}


def bridge_endpoint():
    return os.getenv("VLN_SENSOR_BRIDGE_ENDPOINT", "ipc:///tmp/astra-navigation-bridge.sock")


@dataclass(frozen=True)
class Settings:
    motion_backend: str = os.getenv("VLN_MOTION_BACKEND", "lightnav")
    joystick_topic: str = os.getenv("JOYSTICK_TOPIC", "/wirelesscontroller")
    realsense_color_zmq_addr: str = os.getenv("REALSENSE_COLOR_ZMQ_ADDR", "tcp://127.0.0.1:5558")
    realsense_color_topic: str = os.getenv("REALSENSE_COLOR_TOPIC", "/sensors/realsense/color/image_raw")
    realsense_color_max_width: int = int(os.getenv("REALSENSE_COLOR_MAX_WIDTH", "640"))
    realsense_color_jpeg_quality: int = int(os.getenv("REALSENSE_COLOR_JPEG_QUALITY", "80"))
    phone_image_topic: str = os.getenv("PHONE_IMAGE_TOPIC", "/sensors/phone/image_raw")
    phone_image_freshness_ms: float = float(os.getenv("PHONE_IMAGE_FRESHNESS_MS", "2500"))
    phone_image_hd_topic: str = os.getenv("PHONE_IMAGE_HD_TOPIC", "/sensors/phone/image_hd_raw")
    phone_image_hd_max_width: int = int(os.getenv("PHONE_IMAGE_HD_MAX_WIDTH", "0"))
    phone_image_hd_jpeg_quality: int = int(os.getenv("PHONE_IMAGE_HD_JPEG_QUALITY", "95"))
    phone_image_hd_freshness_ms: float = float(os.getenv("PHONE_IMAGE_HD_FRESHNESS_MS", "2500"))
    insta360_image_topic: str = os.getenv("INSTA360_IMAGE_TOPIC", "/sensors/insta360/image/compressed")
    insta360_video_topic: str = os.getenv("INSTA360_VIDEO_TOPIC", "/sensors/insta360/video/compressed")
    insta360_freshness_ms: float = float(os.getenv("INSTA360_FRESHNESS_MS", "3000"))
    pocket3_image_topic: str = os.getenv("POCKET3_IMAGE_TOPIC", "/sensors/pocket3/image_low_raw")
    pocket3_image_max_width: int = int(os.getenv("POCKET3_IMAGE_MAX_WIDTH", "0"))
    pocket3_image_jpeg_quality: int = int(os.getenv("POCKET3_IMAGE_JPEG_QUALITY", "90"))
    pocket3_image_freshness_ms: float = float(os.getenv("POCKET3_IMAGE_FRESHNESS_MS", "2500"))
    pocket3_image_hd_topic: str = os.getenv("POCKET3_IMAGE_HD_TOPIC", "/sensors/pocket3/image_hd_raw")
    pocket3_image_hd_max_width: int = int(os.getenv("POCKET3_IMAGE_HD_MAX_WIDTH", "0"))
    pocket3_image_hd_jpeg_quality: int = int(os.getenv("POCKET3_IMAGE_HD_JPEG_QUALITY", "95"))
    pocket3_image_hd_freshness_ms: float = float(os.getenv("POCKET3_IMAGE_HD_FRESHNESS_MS", "2500"))
    pocket3_state_topic: str = os.getenv("POCKET3_STATE_TOPIC", "/sensors/pocket3/state")
    pocket3_state_freshness_ms: float = float(os.getenv("POCKET3_STATE_FRESHNESS_MS", "1500"))
    pocket3_control_service: str = os.getenv("POCKET3_CONTROL_SERVICE", "/sensors/pocket3/set_control")
    pocket3_pan_sign: float = float(os.getenv("POCKET3_PAN_SIGN", "-1"))
    pocket3_tilt_sign: float = float(os.getenv("POCKET3_TILT_SIGN", "1"))
    pocket3_pan_zero_deg: float = float(os.getenv("POCKET3_PAN_ZERO_DEG", "0"))
    pocket3_tilt_zero_deg: float = float(os.getenv("POCKET3_TILT_ZERO_DEG", "0"))
    pocket4_image_topic: str = os.getenv("POCKET4_IMAGE_TOPIC", "/sensors/pocket4/image_low_raw")
    pocket4_image_jpeg_quality: int = int(os.getenv("POCKET4_IMAGE_JPEG_QUALITY", "85"))
    pocket4_image_freshness_ms: float = float(os.getenv("POCKET4_IMAGE_FRESHNESS_MS", "2500"))
    pocket4_image_hd_topic: str = os.getenv("POCKET4_IMAGE_HD_TOPIC", "/sensors/pocket4/image_hd_raw")
    pocket4_image_hd_jpeg_quality: int = int(os.getenv("POCKET4_IMAGE_HD_JPEG_QUALITY", "90"))
    pocket4_image_hd_freshness_ms: float = float(os.getenv("POCKET4_IMAGE_HD_FRESHNESS_MS", "3000"))
    pocket4_state_topic: str = os.getenv("POCKET4_STATE_TOPIC", "/sensors/pocket4/state")
    pocket4_state_freshness_ms: float = float(os.getenv("POCKET4_STATE_FRESHNESS_MS", "1500"))
    pocket4_view_service: str = os.getenv("POCKET4_VIEW_SERVICE", "/sensors/pocket4/set_view")
    phone_gps_topic: str = os.getenv("PHONE_GPS_TOPIC", "/sensors/phone/gps/fix")
    phone_gps_freshness_ms: float = float(os.getenv("PHONE_GPS_FRESHNESS_MS", "5000"))
    phone_navigation_topic: str = os.getenv("PHONE_NAVIGATION_TOPIC", "/sensors/phone/navigation")
    phone_navigation_freshness_ms: float = float(os.getenv("PHONE_NAVIGATION_FRESHNESS_MS", "5000"))
    ros_domain_id: str = os.getenv("ROS_DOMAIN_ID", "0")
