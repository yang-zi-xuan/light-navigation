from __future__ import annotations
import math
import os
from dataclasses import dataclass

DEFAULT_BASE_URL = "https://maas-openapi.wanjiedata.com/api/v1"
os.environ.setdefault("OPENAI_BASE_URL", DEFAULT_BASE_URL)
# This key is issued by the MaaS gateway, not platform.openai.com. Tracing posts
# to api.openai.com and would time out or reject the key.
if "api.openai.com" not in os.environ["OPENAI_BASE_URL"]:
    os.environ.setdefault("OPENAI_AGENTS_DISABLE_TRACING", "1")

@dataclass(frozen=True)
class Settings:
    motion_backend: str = os.getenv("VLN_MOTION_BACKEND", "lightnav")
    base_url: str = os.getenv("OPENAI_BASE_URL", DEFAULT_BASE_URL)
    model: str = os.getenv("OPENAI_MODEL", "gpt-6-astra")
    service_tier: str | None = os.getenv("OPENAI_SERVICE_TIER") or None
    reasoning_effort: str | None = os.getenv("OPENAI_REASONING_EFFORT") or None
    d435_addr: str = os.getenv("D435_ZMQ_ADDR", "tcp://127.0.0.1:5556")
    d435_width: int = int(os.getenv("D435_FRAME_WIDTH", "640"))
    d435_height: int = int(os.getenv("D435_FRAME_HEIGHT", "480"))
    livox_cloud_topic: str = os.getenv("LIVOX_CLOUD_TOPIC", "/utlidar/cloud_livox_mid360")
    livox_imu_topic: str = os.getenv("LIVOX_IMU_TOPIC", "/utlidar/imu_livox_mid360")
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
    pocket3_control_timeout_ms: float = float(os.getenv("POCKET3_CONTROL_TIMEOUT_MS", "1500"))
    pocket3_angle_tolerance_deg: float = float(os.getenv("POCKET3_ANGLE_TOLERANCE_DEG", "10"))
    pocket4_image_topic: str = os.getenv("POCKET4_IMAGE_TOPIC", "/sensors/pocket4/image_low_raw")
    pocket4_image_jpeg_quality: int = int(os.getenv("POCKET4_IMAGE_JPEG_QUALITY", "85"))
    pocket4_image_freshness_ms: float = float(os.getenv("POCKET4_IMAGE_FRESHNESS_MS", "2500"))
    pocket4_image_hd_topic: str = os.getenv("POCKET4_IMAGE_HD_TOPIC", "/sensors/pocket4/image_hd_raw")
    pocket4_image_hd_jpeg_quality: int = int(os.getenv("POCKET4_IMAGE_HD_JPEG_QUALITY", "90"))
    pocket4_image_hd_freshness_ms: float = float(os.getenv("POCKET4_IMAGE_HD_FRESHNESS_MS", "3000"))
    pocket4_state_topic: str = os.getenv("POCKET4_STATE_TOPIC", "/sensors/pocket4/state")
    pocket4_state_freshness_ms: float = float(os.getenv("POCKET4_STATE_FRESHNESS_MS", "1500"))
    pocket4_view_service: str = os.getenv("POCKET4_VIEW_SERVICE", "/sensors/pocket4/set_view")
    pocket4_view_timeout_ms: float = float(os.getenv("POCKET4_VIEW_TIMEOUT_MS", "1500"))
    phone_gps_topic: str = os.getenv("PHONE_GPS_TOPIC", "/sensors/phone/gps/fix")
    phone_gps_freshness_ms: float = float(os.getenv("PHONE_GPS_FRESHNESS_MS", "5000"))
    phone_navigation_topic: str = os.getenv("PHONE_NAVIGATION_TOPIC", "/sensors/phone/navigation")
    phone_navigation_freshness_ms: float = float(os.getenv("PHONE_NAVIGATION_FRESHNESS_MS", "5000"))
    phone_coarse_location_enabled: bool = os.getenv("PHONE_COARSE_LOCATION_ENABLED", "1").strip().lower() not in {"0", "false", "no", "off"}
    phone_navigation_target_enabled: bool = os.getenv("PHONE_NAVIGATION_TARGET_ENABLED", "1").strip().lower() not in {"0", "false", "no", "off"}
    phone_navigation_target_reader: str = os.getenv("VLN_PHONE_NAVIGATION_TARGET_READER", "")
    phone_navigation_target_python: str = os.getenv("VLN_PHONE_NAVIGATION_TARGET_PYTHON", "")
    phone_context_fallback: bool = os.getenv("VLN_PHONE_CONTEXT_FALLBACK", "1").strip().lower() not in {"0", "false", "no", "off"}
    phone_context_reader: str = os.getenv("VLN_PHONE_CONTEXT_READER", "")
    phone_context_python: str = os.getenv("VLN_PHONE_CONTEXT_PYTHON", "")
    ros_domain_id: str = os.getenv("ROS_DOMAIN_ID", "0")
    # Zero disables the corresponding whole-task limit; positive values opt in.
    vln_max_cycles: int = int(os.getenv("VLN_MAX_CYCLES", "0"))
    vln_max_seconds: float = float(os.getenv("VLN_MAX_SECONDS", "0"))
    prompt_docs_enabled: bool = os.getenv("VLN_PROMPT_DOCS_ENABLED", "1").strip().lower() not in {"0", "false", "no", "off"}

    def __post_init__(self):
        if isinstance(self.vln_max_cycles, bool) or not isinstance(self.vln_max_cycles, int) or self.vln_max_cycles < 0:
            raise ValueError("VLN_MAX_CYCLES must be a nonnegative integer; 0 means unlimited")
        if (isinstance(self.vln_max_seconds, bool) or not isinstance(self.vln_max_seconds, (int, float))
                or not math.isfinite(self.vln_max_seconds) or self.vln_max_seconds < 0):
            raise ValueError("VLN_MAX_SECONDS must be finite and nonnegative; 0 means unlimited")
