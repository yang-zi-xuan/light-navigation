"""One JSON tool call per process with a durable, locked session receipt ledger."""
from __future__ import annotations

import argparse
import asyncio
import base64
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import sys
import tempfile

from .codex_runtime import JOURNALED_TOOLS, RobotRuntime
from .codex_tools import TOOLS
from .config import bridge_endpoint


def default_state_dir():
    configured = os.getenv("LONGAN_CODEX_STATE_DIR")
    if configured:
        return Path(configured)
    checkout = Path(__file__).resolve().parents[2]
    if (checkout / "VERSIONING.md").is_file():
        return checkout / ".runtime" / "codex"
    # An installed wheel lives under site-packages, not under the checkout.
    return Path(os.getenv("XDG_STATE_HOME", str(Path.home() / ".local" / "state"))) / "longan" / "codex"


def atomic_json(path, data):
    fd, temporary = tempfile.mkstemp(prefix=".session-", dir=path.parent)
    try:
        with os.fdopen(fd, "w") as stream:
            json.dump(data, stream, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


async def run(args, directory, saved, checkpoint):
    endpoint = bridge_endpoint()
    if saved and saved.get("endpoint") != endpoint:
        raise ValueError("session_endpoint_changed: use a new --session")
    persist = lambda value: checkpoint({**value, "endpoint": endpoint})
    runtime = RobotRuntime(args.backend, saved=saved, checkpoint=persist, task_id=args.session,
                           source="astra_cli", journal_enabled=args.tool in JOURNALED_TOOLS)
    try:
        data, frames = await runtime.call(args.tool, json.load(sys.stdin) if args.arguments == "-" else json.loads(args.arguments))
        files = []
        for frame in frames:
            raw = base64.b64decode(frame["data"], validate=True)
            extension = ".png" if frame["mime_type"] == "image/png" else ".jpg"
            name = hashlib.sha256(raw).hexdigest()[:24] + extension
            path = directory / name
            if not path.exists():
                descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
                with os.fdopen(descriptor, "wb") as image_file:
                    image_file.write(raw)
            files.append({"path": str(path), "source": frame["source"], "mime_type": frame["mime_type"]})
        if files:
            data["images"] = files
        return data
    finally:
        persist(runtime.export())
        # A CLI process is one call, not the lifetime of a navigation task.
        await runtime.close(cancel=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("lightnav",), default=os.getenv("VLN_MOTION_BACKEND", "lightnav"))
    parser.add_argument("--session", default="default", help="stable local task name; stop before changing sessions")
    parser.add_argument("--state-dir", type=Path, default=default_state_dir())
    parser.add_argument("--list-tools", action="store_true")
    parser.add_argument("tool", nargs="?", help="tool name from --list-tools")
    parser.add_argument("arguments", nargs="?", default="{}", help="JSON object, same contract as MCP")
    args = parser.parse_args(argv)
    if args.list_tools:
        tools = {name: {key: value for key, value in definition.items() if key != "handler"}
                 for name, definition in TOOLS.items()}
        print(json.dumps(tools, ensure_ascii=False))
        return
    if not args.tool:
        parser.error("tool required (or --list-tools)")
    if args.tool not in TOOLS:
        print(json.dumps({"ok": False, "error": "unknown_tool"}, separators=(",", ":")))
        sys.exit(1)
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,80}", args.session):
        parser.error("session must contain 1–80 letters, numbers, _ or -")
    directory = args.state_dir.resolve() / args.session
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    path = directory / "session.json"
    with (directory / "session.lock").open("a") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
        try:
            saved = json.loads(path.read_text()) if path.exists() else None
            data = asyncio.run(run(args, directory, saved, lambda value: atomic_json(path, value)))
        except Exception as exc:
            data = {"ok": False, "error": str(exc).split("\n")[0][:500]}
    print(json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")))
    if not data.get("ok"):
        sys.exit(1)


if __name__ == "__main__":
    main()
