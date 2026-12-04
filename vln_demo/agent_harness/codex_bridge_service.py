"""Manage the LightNav navigation bridge independently of terminal/chat lifetime.

This service attaches to the sensor and tracking processes and serves navigation requests.
It does not start sensors or the actuator outlet. Motion is not replayed on restart.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time


UNIT = "robot-navigation-bridge.service"
DEFAULT_ENDPOINT = "ipc:///tmp/longan_codex_bridge.sock"


def quote_unit(value, *, command=False):
    value = str(value)
    if any(char in value for char in "\r\n\x00"):
        raise ValueError("unit values must not contain control characters")
    value = value.replace("\\", "\\\\").replace('"', '\\"').replace("%", "%%")
    if command:
        value = value.replace("$", "$$")
    return '"' + value + '"'


def render_unit(vln, python, endpoint, domain):
    vln = Path(vln).resolve()
    if endpoint != DEFAULT_ENDPOINT:
        raise ValueError("the managed service uses " + DEFAULT_ENDPOINT
                         + "; use --bridge-only for a custom endpoint")
    if not str(domain).isdigit() or not 0 <= int(domain) <= 232:
        raise ValueError("invalid ROS_DOMAIN_ID")
    return "\n".join([
        "# Managed by run_codex.sh --bridge-service install.",
        "[Unit]",
        "Description=Robot navigation observation and request bridge",
        "StartLimitIntervalSec=0",
        "", "[Service]", "Type=exec",
        "WorkingDirectory=" + quote_unit(vln)[1:-1],
        "Environment=" + quote_unit("PYTHONPATH=" + str(vln)),
        "Environment=" + quote_unit("VLN_SENSOR_BRIDGE_ENDPOINT=" + endpoint),
        "Environment=" + quote_unit("ROS_DOMAIN_ID=" + str(domain)),
        "Environment=" + quote_unit("VLN_CODEX_PYTHON=" + str(python)),
        "EnvironmentFile=-%h/.config/astra/lightnav.env",
        "ExecStart=/usr/bin/bash " + quote_unit(vln / "run_codex.sh", command=True)
        + " --backend lightnav --bridge-only",
        "ExecStartPost=" + quote_unit(python, command=True)
        + " -m agent_harness.codex_bridge_service wait-ready --timeout 20",
        "Restart=always", "RestartSec=2", "RestartPreventExitStatus=73",
        "TimeoutStartSec=30", "TimeoutStopSec=10", "KillMode=control-group",
        "UMask=0077", "StandardOutput=journal", "StandardError=journal",
        "", "[Install]", "WantedBy=default.target", "",
    ])


def probe(endpoint, timeout_ms=300):
    import zmq
    sock = zmq.Context.instance().socket(zmq.REQ)
    sock.setsockopt(zmq.LINGER, 0)
    sock.setsockopt(zmq.IMMEDIATE, 1)
    sock.setsockopt(zmq.SNDTIMEO, timeout_ms)
    sock.setsockopt(zmq.RCVTIMEO, timeout_ms)
    sock.connect(endpoint)
    try:
        sock.send_json({"op": "capabilities"})
        reply = sock.recv_json()
        return reply if isinstance(reply, dict) else None
    except (zmq.ZMQError, ValueError):
        return None
    finally:
        sock.close(0)


def wait_ready(endpoint, timeout):
    deadline = time.monotonic() + timeout
    while True:
        reply = probe(endpoint)
        if reply and reply.get("ok"):
            if reply.get("motion_backend") != "lightnav":
                raise RuntimeError("endpoint belongs to a different backend")
            return reply
        if time.monotonic() >= deadline:
            raise RuntimeError("subscription bridge did not answer capabilities before timeout")
        time.sleep(.1)


def systemctl(*args, check=True):
    return subprocess.run(["systemctl", "--user", *args], check=check)


def install(vln, python, endpoint, domain, config_home):
    unit_path = Path(config_home) / "systemd/user" / UNIT
    content = render_unit(vln, python, endpoint, domain)
    previous = unit_path.read_text(encoding="utf-8") if unit_path.exists() else None
    old_managed_unit = content.replace(
        " --backend lightnav --bridge-only", " --backend lidar --bridge-only"
    ).replace("EnvironmentFile=-%h/.config/astra/lightnav.env\n", "")
    upgrading = previous == old_managed_unit
    if previous is not None and previous != content and not upgrading:
        raise RuntimeError("existing unit differs; use --bridge-service uninstall before changing its checkout or endpoint")
    active = subprocess.run(["systemctl", "--user", "is-active", "--quiet", UNIT]).returncode == 0
    if not active and probe(endpoint) is not None:
        raise RuntimeError("endpoint already has a bridge; stop its own launcher before installing the managed service")
    unit_path.parent.mkdir(parents=True, exist_ok=True)
    temporary = unit_path.with_suffix(".service.tmp")
    temporary.write_text(content, encoding="utf-8")
    temporary.chmod(0o600)
    temporary.replace(unit_path)
    systemctl("daemon-reload")
    if upgrading and active:
        systemctl("enable", UNIT)
        systemctl("restart", UNIT)
    else:
        systemctl("enable", "--now", UNIT)
    wait_ready(endpoint, 20)
    return unit_path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("install", "start", "stop", "status", "uninstall", "wait-ready"))
    parser.add_argument("--timeout", type=float, default=20)
    args = parser.parse_args(argv)
    endpoint = (os.getenv("VLN_SENSOR_BRIDGE_ENDPOINT", DEFAULT_ENDPOINT)
                if args.action in {"install", "wait-ready"} else DEFAULT_ENDPOINT)
    config_home = Path(os.getenv("XDG_CONFIG_HOME", str(Path.home() / ".config")))
    try:
        if args.action == "install":
            path = install(Path(__file__).resolve().parents[1], sys.executable, endpoint,
                           os.getenv("ROS_DOMAIN_ID", "0"), config_home)
            print(json.dumps({"ok": True, "unit": UNIT, "path": str(path), "endpoint": endpoint}))
        elif args.action == "wait-ready":
            wait_ready(endpoint, args.timeout)
        elif args.action == "start":
            systemctl("start", UNIT)
            wait_ready(endpoint, args.timeout)
        elif args.action == "stop":
            systemctl("stop", UNIT)
        elif args.action == "status":
            sys.exit(systemctl("status", "--no-pager", UNIT, check=False).returncode)
        elif args.action == "uninstall":
            path = config_home / "systemd/user" / UNIT
            systemctl("disable", "--now", UNIT)
            if path.exists():
                path.unlink()
            systemctl("daemon-reload")
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
