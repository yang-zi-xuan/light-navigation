"""Shared operator preference for adding phone walking directions to LightNav."""

import json
import os
import sys
from pathlib import Path


def _flag():
    config = os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config"
    return Path(config).expanduser() / "astra" / "lightnav-amap.enabled"


def enabled():
    return _flag().is_file()


def configure(operation="status"):
    flag = _flag()
    if operation == "on":
        flag.parent.mkdir(parents=True, exist_ok=True)
        flag.touch(mode=0o600, exist_ok=True)
    elif operation == "off":
        flag.unlink(missing_ok=True)
    elif operation != "status":
        raise ValueError("可选操作为 on、off 或 status。")
    return {"amap_guidance_enabled": enabled()}


if __name__ == "__main__":
    print(json.dumps(configure(sys.argv[1] if len(sys.argv) > 1 else "status")))
