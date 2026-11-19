"""Bridge-owned, one-way input to the arm planner. The ROS side also runs on Python 3.8."""
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import threading
import uuid


ARM_ACTIONS = frozenset({"robot_arm_move", "robot_arm_step", "robot_arm_release"})
_PACKET_SIZE = 8192


class ArmSubmission:
    """One planner for all clients of this bridge, with an ordered, bounded local socket."""

    def __init__(self, endpoint, python=None):
        self.endpoint = endpoint
        workspace = Path(os.environ.get("G1_WORKSPACE_ROOT", "/home/unitree/astra-navigation"))
        self.python = python or os.environ.get("VLN_CODEX_PYTHON") or str(
            workspace / "vln_demo/.venv-codex/bin/python")
        self.generation = uuid.uuid4().hex
        self.lock = threading.Lock()
        self.stream = None
        self.process = None
        self.closed = False
        self.submitted = {}

    def _start(self):
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        try:
            parent.setblocking(False)
            env = dict(os.environ, VLN_SENSOR_BRIDGE_ENDPOINT=self.endpoint,
                       PYTHONPATH=str(Path(__file__).resolve().parents[1]))
            env.pop("LD_PRELOAD", None)
            self.process = subprocess.Popen(
                [self.python, "-m", "agent_harness.arm_submission", str(child.fileno()), self.generation],
                env=env, pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL)
            self.stream = parent
        except BaseException:
            parent.close()
            raise
        finally:
            child.close()

    def submit(self, payload):
        action, args, client = payload.get("tool"), payload.get("args"), payload.get("client")
        if (not isinstance(action, str) or action not in ARM_ACTIONS | {"robot_stop"} or not isinstance(args, dict)
                or not isinstance(client, str) or not client):
            return {"ok": False, "error": "invalid_arm_submission"}
        rid = args.get("request_id")
        if action != "robot_stop" and (not isinstance(rid, str) or not 0 < len(rid) <= 80):
            return {"ok": False, "error": "invalid_arm_submission"}
        message = json.dumps([action, args, client], ensure_ascii=False, sort_keys=True, allow_nan=False).encode()
        if len(message) > _PACKET_SIZE:
            return {"ok": False, "error": "arm_command_too_large"}
        with self.lock:
            if self.closed:
                return {"ok": False, "error": "arm_dispatch_closed"}
            if self.process is not None and self.process.poll() is not None:
                return {"ok": False, "error": "arm_dispatch_unavailable"}
            key = client, rid
            signature = hashlib.sha256(message).digest()
            if action != "robot_stop" and key in self.submitted:
                if self.submitted[key] != signature:
                    return {"ok": False, "error": "request_id_conflict"}
                return {"ok": True}
            try:
                if self.stream is None:
                    if action == "robot_stop" and not self.submitted:
                        return {"ok": True}
                    self._start()
                self.stream.send(message)
                if action != "robot_stop":
                    self.submitted[key] = signature
            except BlockingIOError:
                return {"ok": False, "error": "arm_command_queue_full"}
            except OSError as exc:
                return {"ok": False, "error": "arm_dispatch_unavailable", "detail": str(exc)}
        return {"ok": True}

    def close(self):
        with self.lock:
            self.closed = True
            if self.stream is None:
                return
            self.stream.close()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()


async def serve_commands(stream, generation):
    import asyncio
    import logging
    from jsonschema.exceptions import ValidationError
    from .codex_runtime import RobotRuntime, transport
    from .codex_tools import validate

    def request(payload, timeout_ms):
        return transport(dict(payload, arm_worker_generation=generation), timeout_ms)

    runtime = RobotRuntime(controller="official", request=request, task_id="shared_" + generation)
    loop = asyncio.get_running_loop()
    stream.setblocking(False)
    ordinary = ("robot_arm_move", "robot_arm_step")
    queued = []
    active = active_tool = interrupt = None

    async def execute(tool, args):
        try:
            if tool == "robot_stop":
                result = await runtime.arm_stop(args["reason"])
            elif tool == "robot_arm_move":
                result = await runtime.arm_move(args)
            elif tool == "robot_arm_release":
                result = await runtime.arm_release(args)
            else:
                result = await runtime.arm_step(args)
            if result and not result.get("ok"):
                logging.warning("arm command %s %s: %s", tool, args.get("request_id"), result.get("error"))
            # The bridge owns idempotency. Keep the most recent accepted trajectory
            # and unresolved writes so a future stop or replacement can fence them.
            last_move = next((rid for rid in reversed(runtime.records)
                              if runtime.records[rid].get("wire_id") and runtime.records[rid]["backend"] == "arm"
                              and runtime.records[rid]["receipt"].get("status") == "executing"), None)
            for rid, record in list(runtime.records.items()):
                if rid == last_move or rid in runtime.arm_requests:
                    continue
                if record["backend"] == "arm_step":
                    if not record.get("closed"):
                        continue
                elif record["receipt"].get("arm_outcome_unknown") and not record.get("handback_observed"):
                    continue
                del runtime.records[rid]
        except Exception:
            logging.exception("arm command %s failed", tool)

    async def read_command():
        while True:
            message = await loop.sock_recv(stream, _PACKET_SIZE)
            if not message:
                return None
            try:
                tool, args, client = json.loads(message)
                validate(tool, args, runtime.tools)
                if tool != "robot_stop":
                    args["request_id"] = hashlib.sha256(
                        json.dumps([client, args["request_id"]], ensure_ascii=False).encode()).hexdigest()
                return tool, args
            except (KeyError, ValueError, TypeError, ValidationError) as exc:
                logging.warning("invalid arm command: %s", exc)

    receive = asyncio.create_task(read_command())
    try:
        while True:
            tasks = [task for task in (receive, active, interrupt) if task is not None]
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            if active in done:
                active = active_tool = None
            if interrupt in done:
                interrupt = None
            if receive in done:
                command = receive.result()
                if command is None:
                    break
                tool, args = command
                receive = asyncio.create_task(read_command())
                if tool in ordinary:
                    if tool == "robot_arm_move" and (not queued or queued[-1][0] == tool):
                        if queued:
                            queued.pop()  # Replace a target that has not started planning.
                        if not queued and active_tool == tool:
                            for request in runtime.arm_requests.values():
                                request["superseded_by"] = args["request_id"]
                    if len(queued) >= 32:
                        # Under saturation retain the newest target and keep reading stop/release.
                        oldest = next(i for i, item in enumerate(queued) if item[0] in ordinary)
                        dropped_tool, dropped_args = queued.pop(oldest)
                        logging.warning("arm queue saturated, superseded %s %s", dropped_tool, dropped_args["request_id"])
                    queued.append((tool, args))
                else:
                    # A stop or release invalidates every waiting move/step. Preserve a
                    # queued release, including when followed by an explicit stop.
                    queued = [item for item in queued if item[0] not in ordinary and item[0] != tool]
                    if active_tool in ordinary:
                        if interrupt is None:
                            interrupt = asyncio.create_task(execute("robot_stop", {"reason": args["reason"]}))
                        if tool == "robot_arm_release":
                            queued.append((tool, args))
                    else:
                        queued.append((tool, args))
            if active is None and interrupt is None and queued:
                active_tool, args = queued.pop(0)
                active = asyncio.create_task(execute(active_tool, args))
    finally:
        tasks = [task for task in (receive, active, interrupt) if task is not None]
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        await runtime.close(cancel=False)


if __name__ == "__main__":
    import asyncio
    import sys
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        asyncio.run(serve_commands(channel, sys.argv[2]))
