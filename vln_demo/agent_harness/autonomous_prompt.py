"""Compatibility names for the single model-facing navigation manual."""
from .navigation_manual import read_manual

COMMON_INSTRUCTIONS = read_manual()
DIRECT_CONTEXT = ""
LIDAR_HIERARCHY_CONTEXT = ""
NAV_INSTRUCTIONS = COMMON_INSTRUCTIONS


def instructions_for_backend(backend):
    if backend not in {"lidar", "direct"}:
        raise ValueError("Unknown motion backend: " + str(backend))
    return read_manual()
