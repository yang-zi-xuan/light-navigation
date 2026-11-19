"""Local DFQ command service shared by stdio clients and one-shot CLI calls."""
from __future__ import annotations

import asyncio
import contextlib
import errno
import hashlib
import json
import logging
import os
from pathlib import Path
import signal
import socket
import sqlite3
import struct
import sys
import threading

from .inspire_dfq_control import InspireDFQController


IDLE_SECONDS = 30
QUEUE_LIMIT = 32
COMPLETION_TIMEOUT_S = 90


def _options(left_port=None, right_port=None, left_id=1, right_id=1, actuate=False,
             state_dir=None, force_limit=100, finger_force=None, speed_limit=100):
    if state_dir is None:
        home = Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local/state"))
        state_dir = home / "astra-navigation/inspire-dfq"
    return dict(left_port=left_port, right_port=right_port, left_id=left_id, right_id=right_id,
                actuate=actuate, state_dir=os.path.realpath(state_dir), force_limit=force_limit,
                finger_force=finger_force, speed_limit=speed_limit)


def _address(options):
    # Linux abstract sockets disappear on process exit and have no path-length
    # dependency on the configured receipt directory.
    key = hashlib.sha256(os.fsencode(options["state_dir"])).hexdigest()
    return f"\0inspire-dfq-{os.getuid()}-{key}"


def _same_user(writer):
    cred = writer.get_extra_info("socket").getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12)
    return struct.unpack("3i", cred)[1] == os.getuid()


def _line(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode() + b"\n"


class BrokerClient:
    def __init__(self, **options):
        self.options = _options(**options)

    async def call(self, name, arguments):
        if name != "inspire_dfq_state" and not self.options["actuate"]:
            return {"ok": False, "error": "read_only"}
        address = _address(self.options)
        try:
            reader, writer = await asyncio.open_unix_connection(address)
        except (ConnectionRefusedError, FileNotFoundError):
            # The broker binds before opening hardware. Concurrent launches elect
            # one listener atomically via bind(), with no inherited client pipes.
            proc = await asyncio.create_subprocess_exec(
                sys.executable, "-m", "agent_harness.inspire_dfq_broker",
                json.dumps(self.options), stdin=asyncio.subprocess.DEVNULL,
                stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL,
                start_new_session=True)
            deadline = asyncio.get_running_loop().time() + 10
            while True:
                try:
                    reader, writer = await asyncio.open_unix_connection(address)
                    break
                except (ConnectionRefusedError, FileNotFoundError):
                    if proc.returncode not in (None, 0) or asyncio.get_running_loop().time() >= deadline:
                        raise RuntimeError("shared DFQ service failed to start")
                    await asyncio.sleep(.05)
        try:
            if not _same_user(writer):
                raise PermissionError("shared DFQ service belongs to another user")
            writer.write(_line([self.options, name, arguments]))
            await writer.drain()
            # Once submitted, never reconnect and repeat an uncertain request.
            try:
                reply = await asyncio.wait_for(reader.readline(), COMPLETION_TIMEOUT_S)
            except asyncio.TimeoutError:
                return {"ok": False, "request_id": arguments.get("request_id"),
                        "status": "outcome_unknown", "completed": False,
                        "error": "completion_receipt_timeout", "outcome_unknown": True}
            if not reply:
                return {"ok": False, "request_id": arguments.get("request_id"),
                        "status": "outcome_unknown", "completed": False,
                        "error": "completion_receipt_disconnected", "outcome_unknown": True}
            return json.loads(reply)
        finally:
            writer.close()
            await writer.wait_closed()


class _CommandService:
    def __init__(self, controller, options):
        self.controller, self.options = controller, options
        self.pending = {}
        self.tails = {}
        self.state_lock = asyncio.Lock()
        self.reader = sqlite3.connect(str(controller.state_dir / "receipts.sqlite3"))
        self.reader.execute("PRAGMA query_only=ON")

    def schedule(self, sides, method, arguments):
        # Reserve the order for *both* sides before yielding. A two-hand stop
        # must precede subsequent right-hand moves even while its left side waits.
        previous = {self.tails[side] for side in sides if side in self.tails}

        async def run():
            if previous:
                await asyncio.gather(*previous, return_exceptions=True)
            return await asyncio.to_thread(method, **arguments)

        task = asyncio.create_task(run())
        for side in sides:
            self.tails[side] = task
        return task

    async def call(self, options, name, arguments):
        from .inspire_dfq_mcp import valid_arguments
        if not valid_arguments(name, arguments):
            return {"ok": False, "error": "invalid_arguments"}
        for field in ("left_port", "right_port", "left_id", "right_id"):
            left, right = self.options[field], options[field]
            if field.endswith("_port") and left and right:
                left, right = os.path.realpath(left), os.path.realpath(right)
            if left != right:
                return {"ok": False, "error": "hand_configuration_mismatch", "field": field}
        side = arguments.get("side", "both")
        sides = ("left", "right") if side == "both" else (side,)
        if name == "inspire_dfq_state":
            # The controller returns cached feedback when its serial port is
            # busy. A state call must not wait behind a whole move timeout.
            async with self.state_lock:
                result = await asyncio.to_thread(self.controller.state, **arguments)
            result["actuate"] = options["actuate"]
            return result
        if options["actuate"] is not True:
            return {"ok": False, "error": "read_only"}
        if any(not options[hand + "_port"] for hand in sides):
            return {"ok": False, "error": "hand_port_not_configured"}
        for field in ("force_limit", "speed_limit", "finger_force"):
            if self.options[field] != options[field]:
                return {"ok": False, "error": "hand_configuration_mismatch", "field": field}
        request_id = arguments["request_id"]
        operation = name.removeprefix("inspire_dfq_")
        if operation == "stop" and "finger" in arguments:
            operation = "stop_axis"
        signature = self.controller.submission_signature(operation, arguments)
        existing = self.pending.get(request_id)
        if existing is not None:
            if existing[0] != signature:
                return {"ok": False, "error": "request_id_conflict"}
            return await asyncio.shield(existing[-1])
        # A separate SQLite reader avoids blocking submissions on serial I/O
        # under the controller mutex and also deduplicates across broker restarts.
        existing = self.reader.execute("SELECT signature, receipt FROM requests WHERE id=?", (request_id,)).fetchone()
        if existing:
            return json.loads(existing[1]) if existing[0] == signature else {"ok": False, "error": "request_id_conflict"}
        if len(self.pending) >= QUEUE_LIMIT and not operation.startswith("stop"):
            return {"ok": False, "error": "hand_queue_full"}
        cancelled = threading.Event()
        next_goal = threading.Event()
        for _, affected, cancel, replace, _ in self.pending.values():
            if set(affected).intersection(sides):
                if operation.startswith("stop"):
                    cancel.set()
                replace.set()
        if operation in ("move", "move_axis"):
            arguments = dict(arguments, _cancelled=cancelled, _next_goal=next_goal)
        task = self.schedule(sides, getattr(self.controller, operation), arguments)
        self.pending[request_id] = (signature, sides, cancelled, next_goal, task)

        def finished(done):
            self.pending.pop(request_id)
            if not done.cancelled() and done.exception() is not None:
                logging.error("DFQ worker failed for %s", request_id, exc_info=done.exception())

        task.add_done_callback(finished)
        # Waiting clients do not own the worker lifetime: disconnecting or
        # cancelling one waiter must not abandon a submitted physical action.
        return await asyncio.shield(task)


async def serve_broker(options, *, controller_factory=InspireDFQController):
    options = _options(**options)
    controller = None
    service = None
    initialization_error = None
    stop = asyncio.Event()
    active = set()
    loop = asyncio.get_running_loop()
    last_call = loop.time()

    async def handle(reader, writer):
        nonlocal last_call
        active.add(asyncio.current_task())
        try:
            if not _same_user(writer):
                return
            try:
                raw = await asyncio.wait_for(reader.readline(), 5)
                config, name, arguments = json.loads(raw)
                if not isinstance(config, dict) or config["state_dir"] != options["state_dir"]:
                    raise ValueError("invalid DFQ configuration")
                result = initialization_error or await service.call(config, name, arguments)
            except (TypeError, KeyError, ValueError, RuntimeError, OSError, sqlite3.Error) as exc:
                result = {"ok": False, "error": "hand_interface_error", "detail": str(exc)}
            writer.write(_line(result))
            await writer.drain()
        finally:
            last_call = loop.time()
            active.discard(asyncio.current_task())
            writer.close()
            with contextlib.suppress(ConnectionError):
                await writer.wait_closed()
            if initialization_error:
                stop.set()

    try:
        server = await asyncio.start_unix_server(handle, _address(options), start_serving=False)
    except OSError as exc:
        if exc.errno == errno.EADDRINUSE:
            return
        raise
    try:
        try:
            controller = controller_factory(**dict(options, actuate=True))
            service = _CommandService(controller, options)
        except BlockingIOError:
            initialization_error = {"ok": False, "error": "legacy_controller_in_use",
                                    "detail": "请断开仍持有控制锁的旧版灵巧手进程，再用新版重连。"}
        except (ValueError, OSError, RuntimeError, sqlite3.Error) as exc:
            initialization_error = {"ok": False, "error": "hand_interface_error", "detail": str(exc)}
        await server.start_serving()
        for sig in (signal.SIGTERM, signal.SIGINT):
            loop.add_signal_handler(sig, stop.set)
        while not stop.is_set():
            try:
                await asyncio.wait_for(stop.wait(), IDLE_SECONDS)
            except asyncio.TimeoutError:
                if not active and not (service and service.pending) and loop.time() - last_call >= IDLE_SECONDS:
                    break
    finally:
        server.close()
        await server.wait_closed()
        if active:
            await asyncio.gather(*active, return_exceptions=True)
        if service and service.pending:
            await asyncio.gather(*(entry[-1] for entry in service.pending.values()), return_exceptions=True)
        if service:
            service.reader.close()
        if controller:
            controller.close()


if __name__ == "__main__":
    asyncio.run(serve_broker(json.loads(sys.argv[1])))
