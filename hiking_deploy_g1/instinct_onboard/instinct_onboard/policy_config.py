"""Resolve the selected D435 variant for capture, inference and engine builds."""

import math
import os
from pathlib import Path

import yaml


def load_policy_config(path):
    with open(path, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    policy = config["policies"]["d435_student"]
    if "variant" in policy:
        selected = policy["variants"][policy["variant"]]
        for key, value in selected.items():
            if key == "depth":
                policy[key] = {**policy.get(key, {}), **value}
            else:
                policy[key] = value
        config["camera"]["stream_fps"] = selected["stream_fps"]
    return config


def navigation_speed_limits(path=None):
    """Return common wire scales and the widest reachable handheld speed envelope."""
    if path is None:
        path = os.environ.get("ASTRA_LOCO_CONFIG")
    if not path:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory("navigation_bridge")) / "config/g1_four_policies.yaml"
    config = load_policy_config(path)
    common = config["command"]
    encoder = dict.fromkeys(("forward_speed_mps", "backward_speed_mps", "lateral_speed_mps",
                             "yaw_speed_rad_s"), 0.0)
    planar_limit = yaw_limit = 0.0
    for policy in config["policies"].values():
        command = policy.get("command", {})
        forward = float(command.get("forward_scale", common["linear_scale"]))
        backward = float(command.get("backward_scale", common["linear_scale"]))
        lateral = float(command.get("lateral_scale", common["lateral_scale"]))
        yaw = float(command.get("yaw_scale", common["yaw_scale"]))
        encoder["forward_speed_mps"] = max(encoder["forward_speed_mps"], forward)
        encoder["backward_speed_mps"] = max(encoder["backward_speed_mps"], backward)
        encoder["lateral_speed_mps"] = max(encoder["lateral_speed_mps"], lateral)
        encoder["yaw_speed_rad_s"] = max(encoder["yaw_speed_rad_s"], yaw)
        planar = math.hypot(max(forward, backward), lateral)
        linear_cap = float(command.get("linear_speed_limit", 0))
        yaw_cap = float(command.get("yaw_speed_limit", 0))
        planar_limit = max(planar_limit, min(planar, linear_cap) if linear_cap > 0 else planar)
        yaw_limit = max(yaw_limit, min(yaw, yaw_cap) if yaw_cap > 0 else yaw)
    encoder["deadband"] = float(common["deadband"])
    return encoder, {"planar_speed_limit_mps": planar_limit, "yaw_rate_limit_rad_s": yaw_limit}
