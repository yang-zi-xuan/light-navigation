"""Small helpers for consistent sensor diagnostics."""
from __future__ import annotations

from typing import Mapping, Optional

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue


def _level_value(level: object) -> bytes:
    """Normalize Foxy uint8 values to the generated message's byte field."""
    if isinstance(level, bytes):
        if len(level) != 1:
            raise ValueError("diagnostic level must contain one byte")
        return level
    return bytes((int(level),))


def diagnostic(name: str, message: str, level: int = DiagnosticStatus.OK,
               values: Optional[Mapping[str, object]] = None,
               hardware_id: str = "sensor_hub") -> DiagnosticStatus:
    status = DiagnosticStatus()
    status.name = name
    status.message = message
    status.level = _level_value(level)
    status.hardware_id = hardware_id
    status.values = [KeyValue(key=str(key), value=str(value)) for key, value in (values or {}).items()]
    return status


def stale_level(age_seconds: Optional[float], timeout_seconds: float) -> bytes:
    if age_seconds is None:
        return _level_value(DiagnosticStatus.WARN)
    return _level_value(DiagnosticStatus.OK if age_seconds <= timeout_seconds else DiagnosticStatus.WARN)
