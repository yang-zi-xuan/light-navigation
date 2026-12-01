"""Locomotion controller selected for this run (Python 3.8 compatible).

The operator picks the controller when starting the lidar motion mode
(``fusion_control.sh start --controller custom|official|sonic``); it does not change
during a task. That one choice selects the model-facing tool set, the open-loop
walking calibration and the controller-specific lines of the manual, the same
static way ``pocket_camera`` selects the camera.

The start entry records its choice in ``lidar_navigation/runtime/controller.json``
(written by ``lidar_navigation/scripts/controller_selection.py``). Only the MCP
launcher names that file, through LONGAN_CONTROLLER_FILE, so a process started
without it (every unit test) sees the default. LONGAN_CONTROLLER and
LONGAN_END_EFFECTOR override the file; LONGAN_ARM=0 withholds the arm tools.
"""
from __future__ import annotations

import json
import os
from pathlib import Path

CONTROLLERS = ("custom", "official", "sonic")
END_EFFECTORS = ("rubber_hand", "dex3", "inspire_dfq")
DEFAULT_CONTROLLER = "custom"
DEFAULT_END_EFFECTOR = "rubber_hand"
_OFF = {"0", "false", "no", "off"}


def _process_start_time(pid, proc):
    try:
        stat = (Path(proc) / str(pid) / "stat").read_text()
        return int(stat.rpartition(")")[2].split()[19])
    except (OSError, ValueError, IndexError):
        return None


def read_selection(path, proc="/proc"):
    """The start entry's recorded selection, or None when absent, damaged or stale.

    The record names the lifecycle owner by PID and start time; a file left by a
    reboot or a killed owner no longer describes a running outlet.
    """
    try:
        value = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(value, dict) or value.get("controller") not in CONTROLLERS:
        return None
    started = _process_start_time(value.get("owner_pid"), proc)
    if started is None or started != value.get("owner_start_time"):
        return None
    return value


def _override(environ, name, allowed):
    value = (environ.get(name) or "").strip().lower()
    if not value:
        return None
    if value not in allowed:
        raise ValueError(name + " must be one of: " + ", ".join(allowed))
    return value


def active_selection(environ=None):
    """Controller and end effector for this process, and where each came from."""
    environ = os.environ if environ is None else environ
    recorded = None
    path = (environ.get("LONGAN_CONTROLLER_FILE") or "").strip()
    if path:
        recorded = read_selection(path)
    controller = _override(environ, "LONGAN_CONTROLLER", CONTROLLERS)
    end_effector = _override(environ, "LONGAN_END_EFFECTOR", END_EFFECTORS)
    source = "environment" if controller else "start_entry" if recorded else "default"
    if controller is None:
        controller = recorded["controller"] if recorded else DEFAULT_CONTROLLER
    if end_effector is None:
        end_effector = recorded.get("end_effector") if recorded else None
        if end_effector not in END_EFFECTORS:
            end_effector = DEFAULT_END_EFFECTOR
    return {"controller": controller, "end_effector": end_effector, "source": source}


def active_controller(environ=None):
    return active_selection(environ)["controller"]


def active_end_effector(environ=None):
    return active_selection(environ)["end_effector"]


def arm_enabled(controller=None, environ=None):
    """Expose the selected controller’s supported arm tools."""
    environ = os.environ if environ is None else environ
    controller = controller or active_controller(environ)
    return controller in {"official", "sonic"} and (environ.get("LONGAN_ARM") or "").strip().lower() not in _OFF


def features(controller=None, environ=None):
    """Manual tags switched on by the controller: its own name, plus ``arm``."""
    controller = controller or active_controller(environ)
    if controller not in CONTROLLERS:
        raise ValueError("unknown controller: " + str(controller))
    arm_tag = "sonic_arm" if controller == "sonic" else "arm"
    return (controller, arm_tag) if arm_enabled(controller, environ) else (controller,)
