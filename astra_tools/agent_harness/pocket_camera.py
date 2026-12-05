"""Select the model-facing Pocket camera: pocket3, pocket4 or none.

One switch: the navigation sensor profile's ``drivers`` block decides which camera
node runs, and the same block selects that camera's sources, tools and manual
text. LONGAN_POCKET_CAMERA overrides the model-facing selection. Only the driver flags
are read, line by line, so the model process needs no YAML dependency.
"""
from __future__ import annotations

import os
from pathlib import Path
import re

CAMERAS = ("pocket3", "pocket4", "none")
DEFAULT_CAMERA = "pocket4"
DEFAULT_SENSOR_CONFIG = (Path(__file__).resolve().parents[2]
                         / "zixuan.yang-dev/sensor_hub/config/sensors_g1_15_navigation.yaml")


def drivers_enabled(text: str) -> dict:
    """Map driver name to its ``enabled`` flag inside the top-level ``drivers:`` block."""
    result, in_drivers, current = {}, False, None
    for line in text.splitlines():
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        if not line.startswith(" "):
            in_drivers, current = line.rstrip() == "drivers:", None
            continue
        if not in_drivers:
            continue
        driver = re.fullmatch(r"  ([A-Za-z0-9_]+):\s*", line)
        if driver:
            current = driver[1]
            continue
        flag = re.fullmatch(r"    enabled:\s*(true|false)\s*(#.*)?", line)
        if current and flag:
            result[current] = flag[1] == "true"
    return result


def camera_from_sensor_config(path) -> str | None:
    try:
        flags = drivers_enabled(Path(path).read_text(encoding="utf-8"))
    except OSError:
        return None
    if flags.get("pocket4"):
        return "pocket4"
    if flags.get("pocket3"):
        return "pocket3"
    if "pocket3" in flags or "pocket4" in flags:
        return "none"
    return None


def active_pocket_camera() -> str:
    override = os.getenv("LONGAN_POCKET_CAMERA", "").strip().lower()
    if override:
        if override not in CAMERAS:
            raise ValueError("LONGAN_POCKET_CAMERA must be one of: " + ", ".join(CAMERAS))
        return override
    path = os.getenv("G1_SENSOR_CONFIG") or DEFAULT_SENSOR_CONFIG
    return camera_from_sensor_config(path) or DEFAULT_CAMERA
