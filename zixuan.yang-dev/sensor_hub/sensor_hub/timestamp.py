"""ROS timestamp and message type helpers."""
from __future__ import annotations

import time
from typing import Any, Optional, Tuple


def now_ns() -> int:
    return time.time_ns()


def ros_time_to_ns(stamp: Any) -> Optional[int]:
    if stamp is None or not hasattr(stamp, "sec") or not hasattr(stamp, "nanosec"):
        return None
    try:
        value = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    except (TypeError, ValueError):
        return None
    return value if value > 0 else None


def message_sensor_timestamp(msg: Any) -> Tuple[Optional[int], str]:
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    value = ros_time_to_ns(stamp)
    return value, "header" if value is not None else "receive"


def message_type_name(msg: Any) -> str:
    cls = type(msg)
    module = getattr(cls, "__module__", "")
    name = getattr(cls, "__name__", str(cls))
    if ".msg._" in module:
        package = module.split(".msg._", 1)[0]
        return "{}/msg/{}".format(package, name)
    return "{}.{}".format(module, name) if module else name


def stamp_message(msg: Any, stamp: Any, frame_id: Optional[str] = None) -> None:
    """Set a message header when it has one; silently ignore headerless types."""
    header = getattr(msg, "header", None)
    if header is None:
        return
    header.stamp = stamp
    if frame_id is not None:
        header.frame_id = frame_id
