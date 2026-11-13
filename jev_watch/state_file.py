"""The watcher's published state: one small JSON file, replaced atomically.

This file is the whole interface to other programs. A reader never talks to
the watcher; it reads the file and decides for itself whether the last answer
is still recent enough to use.
"""
from __future__ import annotations

import json
import os
import time
from pathlib import Path

SCHEMA = 1
# The watcher rewrites the file at least this often while it is alive.
HEARTBEAT_S = 5.0


def default_state_dir():
    # /tmp with a per-user directory, like the bridge lock: systemd user
    # services and login shells do not always share XDG_RUNTIME_DIR.
    return Path(os.environ.get("JEV_WATCH_STATE_DIR") or "/tmp/longan-jev-{}".format(os.getuid()))


def write_state(path, document):
    path = Path(path)
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    temporary = path.with_name(".{}.{}.tmp".format(path.name, os.getpid()))
    with open(temporary, "w", encoding="utf-8") as handle:
        json.dump(document, handle, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    os.replace(temporary, path)


def _age_ms(then_ns, now_ns):
    # Times are CLOCK_MONOTONIC, shared by every process on this machine. One
    # that lies ahead of now can only be a leftover from before a reboot.
    if isinstance(then_ns, bool) or not isinstance(then_ns, int) or then_ns > now_ns:
        return None
    return round((now_ns - then_ns) / 1e6)


def read_state(path, max_age_s=2.0, now_ns=None):
    """The published state plus `running`, `answer_age_ms` and `fresh`; None if absent.

    `running`: the watcher wrote the file recently, so `status` is current.
    `fresh`: it is running and the frame behind the last answer reached the
    bridge at most max_age_s ago. The camera took the frame a little earlier
    than that, so treat the age as a lower bound.
    """
    try:
        document = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(document, dict) or document.get("schema") != SCHEMA:
        return None
    now_ns = time.monotonic_ns() if now_ns is None else now_ns
    updated_ms = _age_ms(document.get("updated_monotonic_ns"), now_ns)
    document["running"] = (document.get("status") != "stopped"
                           and updated_ms is not None and updated_ms <= 3 * HEARTBEAT_S * 1000)
    last = document.get("last")
    age_ms = _age_ms(last.get("frame_received_monotonic_ns"), now_ns) if isinstance(last, dict) else None
    document["answer_age_ms"] = age_ms
    document["fresh"] = document["running"] and age_ms is not None and age_ms <= max_age_s * 1000
    return document
