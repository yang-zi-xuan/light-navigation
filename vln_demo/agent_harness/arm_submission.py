"""Bridge-owned arm planner and completion receipts. ROS also runs on Python 3.8."""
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
COMPLETION_TIMEOUT_S = 185.0  # Longest permitted trajectory plus measured settling.
COMPLETION_POLL_S = 0.1


def completion_receipt(result, request_id, tool):
    """A successful dispatch is not a successful movement."""
    fields = ("ok", "status", "error", "reason", "fault", "accepted", "dispatched", "released",
              "state", "arms_lowered", "mode_restore_confirmed", "restored_mode", "arm_outcome_unknown",
              "command_outcome_unknown", "current_status_unknown", "stop_unconfirmed",
              "displacement_verified", "superseded_by", "replayed")
    reply = {key: result[key] for key in fields if key in result}
    completed = bool(result.get("ok")) and not any(result.get(key) for key in (
        "arm_outcome_unknown", "command_outcome_unknown", "current_status_unknown", "stop_unconfirmed"))
    if tool == "robot_arm_release":
        completed = (completed and result.get("released") is True and result.get("completed") is not False
                     and result.get("state") != "unavailable" and result.get("mode_restore_confirmed") is True
                     and not result.get("fault") and not (result.get("arm") or {}).get("fault"))
    else:
        completed = completed and result.get("status") == "finished"
    reply.update(request_id=request_id, ok=completed, completed=completed, terminal=True)
    if completed:
        reply["status"] = "finished"
    elif reply.get("status") in (None, "executing"):
        reply["status"] = "failed" if not result.get("arm_outcome_unknown") else "outcome_unknown"
    return reply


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

    def _receive(self):
        if self.stream is None:
            return
        while True:
            try:
                message = self.stream.recv(_PACKET_SIZE)
            except BlockingIOError:
                return
            except OSError:
                return
            if not message:
                return
            try:
                client, rid, reply = json.loads(message)
                record = self.submitted.get((client, rid))
                if record is not None and isinstance(reply, dict) and reply.get("terminal") is True:
                    record["receipt"] = reply
            except (ValueError, TypeError):
                continue

    def query(self, payload):
        client, rid = payload.get("client"), payload.get("request_id")
        if not isinstance(client, str) or not isinstance(rid, str):
            return {"ok": False, "error": "invalid_arm_submission_query", "terminal": True, "completed": False}
        with self.lock:
            self._receive()
            record = self.submitted.get((client, rid))
            if record is None:
                return {"ok": False, "error": "request_id_unknown", "terminal": True, "completed": False}
            if not record["receipt"].get("terminal") and (self.closed or
                    self.process is not None and self.process.poll() is not None):
                return {"ok": False, "request_id": rid, "error": "arm_dispatch_unavailable",
                        "status": "outcome_unknown", "arm_outcome_unknown": True,
                        "terminal": True, "completed": False}
            return dict(record["receipt"])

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
            self._receive()
            if self.closed:
                return {"ok": False, "error": "arm_dispatch_closed"}
            if self.process is not None and self.process.poll() is not None:
                return {"ok": False, "error": "arm_dispatch_unavailable"}
            key = client, rid
            signature = hashlib.sha256(message).digest()
            if action != "robot_stop" and key in self.submitted:
                if self.submitted[key]["signature"] != signature:
                    return {"ok": False, "error": "request_id_conflict"}
                return dict(self.submitted[key]["receipt"], replayed=True)
            try:
                if self.stream is None:
                    if action == "robot_stop" and not self.submitted:
                        return {"ok": True}
                    self._start()
                self.stream.send(message)
                if action != "robot_stop":
                    self.submitted[key] = {"signature": signature, "receipt": {
                        "ok": True, "accepted": True, "request_id": rid, "status": "queued",
                        "completed": False, "terminal": False}}
            except BlockingIOError:
                return {"ok": False, "error": "arm_command_queue_full"}
            except OSError as exc:
                return {"ok": False, "error": "arm_dispatch_unavailable", "detail": str(exc)}
        return dict(self.submitted[key]["receipt"]) if action != "robot_stop" else {"ok": True}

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
    monitors = set()
    monitored_ids = set()

    async def reply(command, result):
        tool, args, client, original_id = command
        if tool == "robot_stop":
            return
        result = completion_receipt(result, original_id, tool)
        try:
            await loop.sock_sendall(stream, json.dumps(
                [client, original_id, result], ensure_ascii=False, allow_nan=False).encode())
        except (BrokenPipeError, ConnectionResetError):
            pass  # The bridge closed; read_command will end this worker.

    async def wait_finished(command, result):
        tool, args, _, _ = command
        rid = args["request_id"]
        deadline = loop.time() + COMPLETION_TIMEOUT_S
        try:
            while result.get("status") == "executing" or result.get("arm_outcome_unknown") or \
                    result.get("command_outcome_unknown") or result.get("current_status_unknown"):
                if loop.time() >= deadline:
                    result = {**result, "ok": False, "status": "timed_out",
                              "error": "arm_completion_timeout", "current_status_unknown": True}
                    break
                await asyncio.sleep(COMPLETION_POLL_S)
                record = runtime.records.get(rid)
                if record is None:
                    result = {"ok": False, "error": "arm_receipt_lost", "arm_outcome_unknown": True}
                    break
                if tool == "robot_arm_move":
                    result = await runtime.arm_query(rid, record)
                else:
                    result = await runtime.arm_step_update(record, "arm_step_query")
            await reply(command, result)
        except Exception as exc:
            logging.exception("arm completion %s failed", rid)
            await reply(command, {"ok": False, "error": "arm_completion_failed",
                                  "reason": type(exc).__name__, "arm_outcome_unknown": True})
        finally:
            monitored_ids.discard(rid)

    async def execute(command):
        tool, args, _, _ = command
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
            result = result or {"ok": False, "error": "arm_result_missing", "arm_outcome_unknown": True}
            if tool in ordinary and (result.get("status") == "executing" or result.get("arm_outcome_unknown")
                                     or result.get("command_outcome_unknown")):
                monitored_ids.add(args["request_id"])
                monitor = asyncio.create_task(wait_finished(command, result))
                monitors.add(monitor)
                monitor.add_done_callback(monitors.discard)
            else:
                await reply(command, result)
            # The bridge owns idempotency. Keep the most recent accepted trajectory
            # and unresolved writes so a future stop or replacement can fence them.
            last_move = next((rid for rid in reversed(runtime.records)
                              if runtime.records[rid].get("wire_id") and runtime.records[rid]["backend"] == "arm"
                              and runtime.records[rid]["receipt"].get("status") == "executing"), None)
            for rid, record in list(runtime.records.items()):
                if rid == last_move or rid in runtime.arm_requests or rid in monitored_ids:
                    continue
                if record["backend"] == "arm_step":
                    if not record.get("closed"):
                        continue
                elif record["receipt"].get("arm_outcome_unknown") and not record.get("handback_observed"):
                    continue
                del runtime.records[rid]
        except Exception as exc:
            logging.exception("arm command %s failed", tool)
            await reply(command, {"ok": False, "error": "arm_command_failed",
                                  "reason": type(exc).__name__, "arm_outcome_unknown": True})

    async def superseded(command, replacement=None):
        result = {"ok": False, "accepted": False, "dispatched": False,
                  "status": "cancelled", "reason": "superseded" if replacement else "stopped_before_dispatch"}
        if replacement:
            result["superseded_by"] = replacement[3]
        await reply(command, result)

    async def read_command():
        while True:
            try:
                message = await loop.sock_recv(stream, _PACKET_SIZE)
            except ConnectionResetError:
                return None
            if not message:
                return None
            tool = args = client = None
            try:
                tool, args, client = json.loads(message)
                validate(tool, args, runtime.tools)
                original_id = args.get("request_id")
                if tool != "robot_stop":
                    args["request_id"] = hashlib.sha256(
                        json.dumps([client, args["request_id"]], ensure_ascii=False).encode()).hexdigest()
                return tool, args, client, original_id
            except (KeyError, ValueError, TypeError, ValidationError) as exc:
                logging.warning("invalid arm command: %s", exc)
                if isinstance(client, str) and isinstance(args, dict) and isinstance(args.get("request_id"), str):
                    await reply((tool, args, client, args["request_id"]), {
                        "ok": False, "accepted": False, "dispatched": False, "error": "invalid_arm_arguments"})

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
                tool, args, _, _ = command
                receive = asyncio.create_task(read_command())
                if tool in ordinary:
                    if tool == "robot_arm_move" and (not queued or queued[-1][0] == tool):
                        if queued:
                            await superseded(queued.pop(), command)
                        if not queued and active_tool == tool:
                            for request in runtime.arm_requests.values():
                                request["superseded_by"] = args["request_id"]
                    if len(queued) >= 32:
                        # Under saturation retain the newest target and keep reading stop/release.
                        oldest = next((i for i, item in enumerate(queued) if item[0] in ordinary), None)
                        if oldest is None:
                            await reply(command, {"ok": False, "accepted": False, "dispatched": False,
                                                  "error": "arm_command_queue_full"})
                            command = None
                        else:
                            dropped = queued.pop(oldest)
                            dropped_tool, dropped_args = dropped[:2]
                            logging.warning("arm queue saturated, superseded %s %s", dropped_tool, dropped_args["request_id"])
                            await superseded(dropped, command)
                    if command is not None:
                        queued.append(command)
                elif tool == "robot_arm_release":
                    # Handback follows the requested lowering movement. Its measured
                    # pose gate must see that movement finish, never cancel it early.
                    if len(queued) >= 32:
                        await reply(command, {"ok": False, "accepted": False, "dispatched": False,
                                              "error": "arm_command_queue_full"})
                    else:
                        queued.append(command)
                else:
                    # Explicit stop invalidates queued actions, including handback.
                    kept = []
                    for item in queued:
                        if item[0] != "robot_arm_release" and item[0] not in ordinary and item[0] != tool:
                            kept.append(item)
                        else:
                            await superseded(item)
                    queued = kept
                    if active_tool in ordinary or active_tool == "robot_arm_release":
                        if interrupt is None:
                            interrupt = asyncio.create_task(execute(
                                ("robot_stop", {"reason": args["reason"]}, "", None)))
                    else:
                        queued.append(command)
            if active is None and interrupt is None and queued:
                command = queued.pop(0)
                active_tool = command[0]
                active = asyncio.create_task(execute(command))
    finally:
        tasks = [task for task in (receive, active, interrupt) if task is not None] + list(monitors)
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        await runtime.close(cancel=False)


if __name__ == "__main__":
    import asyncio
    import sys
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        asyncio.run(serve_commands(channel, sys.argv[2]))
