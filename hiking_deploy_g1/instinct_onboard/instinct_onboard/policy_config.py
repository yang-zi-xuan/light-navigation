"""Resolve the selected D435 variant for capture, inference and engine builds."""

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
