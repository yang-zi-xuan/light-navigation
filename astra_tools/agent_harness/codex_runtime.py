"""The LightNav tool runtime owns receipts and sends requests to the ROS bridge."""

import asyncio
import copy
import json
import os
import time
import uuid

from .codex_tools import ACTIVE_POCKET_CAMERA, validate
from .config import bridge_endpoint
from .decision_journal import DecisionJournal, safe_emit


JOURNALED_TOOLS = frozenset({"navigation_observe", "navigation_submit", "navigation_stop"})


def failure(error, **details):
    return {"ok": False, "accepted": False, "error": error, **details}


def transport(payload, timeout_ms=4500):
    import zmq

    with zmq.Context.instance().socket(zmq.REQ) as client:
        client.setsockopt(zmq.LINGER, 0)
        client.setsockopt(zmq.SNDTIMEO, 250)
        client.setsockopt(zmq.RCVTIMEO, timeout_ms)
        client.connect(bridge_endpoint())
        try:
            client.send_string(payload if isinstance(payload, str) else json.dumps(payload, allow_nan=False))
            result = client.recv_json()
            if isinstance(result, dict):
                return result
            return failure("invalid_bridge_reply", transport_unknown=True)
        except zmq.Again:
            return failure("bridge_unavailable", transport_unknown=True)


class RobotRuntime:
    def __init__(self, backend="lightnav", request=None, saved=None, checkpoint=None,
                 clock=time.monotonic, task_id=None, journal=None, *, source="astra_mcp",
                 archive_observations=True, journal_enabled=True):
        if backend != "lightnav":
            raise ValueError("backend must be lightnav")
        saved = saved or {}
        if saved and saved.get("backend") != backend:
            raise ValueError("session_backend_changed: use a new --session")
        self.backend = backend
        self.source = source
        self.archive_observations = archive_observations
        self.request = request or transport
        self.clock = clock
        self.checkpoint = checkpoint or (lambda _: None)
        self.owner = saved.get("owner") or "codex_" + uuid.uuid4().hex
        self.task_id = saved.get("task_id") or task_id or os.getenv("LONGAN_NAVIGATION_TASK_ID") or self.owner
        self.dispatched = saved.get("dispatched", False)
        self.motion_lock = asyncio.Lock()
        self.depth = None
        self.journal = journal if journal_enabled else None
        if journal_enabled and self.journal is None and request is None:
            try:
                component = "lightnav_console" if source == "lightnav_console" else "codex_tools"
                self.journal = DecisionJournal(component)
            except Exception:
                pass
        self.emit("runtime.started", restored=bool(saved))

    def emit(self, event, **fields):
        safe_emit(self.journal, event, task_id=self.task_id, owner_id=self.owner,
                  backend=self.backend, source=self.source, **fields)

    def export(self):
        return {"version": 1, "backend": self.backend, "owner": self.owner,
                "task_id": self.task_id, "dispatched": self.dispatched}

    async def rpc(self, payload, timeout_ms=4500):
        try:
            return await asyncio.to_thread(self.request, payload, timeout_ms)
        except Exception as error:
            return failure("bridge_exception", detail=str(error), transport_unknown=True)

    async def status(self):
        result = await self.rpc({"op": "lightnav_status"}, 800)
        return {**result, "backend": self.backend}

    async def observation(self, source):
        if source == "depth":
            from .codex_depth import CodexDepthReader
            if self.depth is None:
                self.depth = CodexDepthReader()
            return await self.depth.read()
        command = {
            "phone": "phone_image",
            "phone_hd": "phone_image_hd",
            "pocket3": "pocket3_image",
            "pocket3_hd": "pocket3_image_hd",
            "pocket4": "pocket4_image",
            "pocket4_hd": "pocket4_image_hd",
            "camera_state": ACTIVE_POCKET_CAMERA + "_state",
            "color": "realsense_color",
        }[source]
        reply = dict(await self.rpc(command, 1500))
        image = reply.pop("jpeg_base64", None)
        mime = reply.pop("mime_type", "image/jpeg")
        frames = ([{"data": image, "mime_type": mime, "source": source}]
                  if image and reply.get("ok") and reply.get("fresh", True) else [])
        return {**reply, "source": source}, frames

    async def observe(self, sources, include_state=False):
        tasks = [self.observation(source) for source in sources]
        if include_state:
            tasks.append(self.status())
        results = await asyncio.gather(*tasks)
        observations, images = [], []
        for metadata, frames in results[:len(sources)]:
            observations.append({**metadata, "image_indices": list(range(len(images), len(images) + len(frames)))})
            images.extend(frames)
        result = {"ok": all(item.get("ok", False) for item in observations),
                  "backend": self.backend, "observations": observations}
        if include_state:
            result["robot"] = results[-1]
        return result, images

    async def navigate(self, instruction, observation_token):
        async with self.motion_lock:
            previous_dispatch = self.dispatched
            self.dispatched = True
            self.checkpoint(self.export())
            result = await self.rpc({"op": "lightnav_navigate", "owner_id": self.owner,
                                     "instruction": instruction, "observation_token": observation_token})
            if result.get("transport_unknown"):
                result["command_outcome_unknown"] = True
            elif not result.get("accepted") and not result.get("command_outcome_unknown"):
                self.dispatched = previous_dispatch
                self.checkpoint(self.export())
            return result

    async def query(self, request_id):
        return await self.rpc({"op": "lightnav_query", "owner_id": self.owner, "request_id": request_id}, 800)

    async def stop(self, reason):
        async with self.motion_lock:
            if not self.dispatched:
                return {"ok": True, "cancelled": False, "reason": "no_session_motion", "scope": "this_session"}
            result = await self.rpc({"op": "lightnav_stop", "owner_id": self.owner, "reason": reason})
            if result.get("ok"):
                self.dispatched = False
                self.checkpoint(self.export())
            elif result.get("transport_unknown"):
                result["command_outcome_unknown"] = True
            return {**result, "scope": "this_session"}

    async def archive_information(self, args, data, images, requested_ns):
        sources = {"phone", "phone_hd", "pocket3", "pocket3_hd", "pocket4", "pocket4_hd"}
        selected = [{**frame, "image_index": index} for index, frame in enumerate(images)
                    if frame["source"] in sources]
        if not selected:
            return None
        observation_id = uuid.uuid4().hex
        try:
            reply = await asyncio.wait_for(self.rpc({
                "op": "archive_information", "observation_id": observation_id,
                "task_id": self.task_id, "owner_id": self.owner, "tool": "navigation_observe",
                "arguments": copy.deepcopy(args), "result": copy.deepcopy(data),
                "requested_ns": requested_ns, "returned_ns": time.time_ns(),
                "images": selected,
            }, 800), timeout=0.8)
            description = reply.get("information_archive")
            if isinstance(description, dict):
                return {"observation_id": observation_id, **description}
            error = reply.get("error", "invalid_archive_reply")
            if error in {"unknown request", "unknown_operation"}:
                error = "information_archive_unsupported"
        except Exception as exc:
            return {"status": "error", "error": "information_archive_enqueue_failed",
                    "exception": type(exc).__name__, "observation_id": observation_id}
        return {"status": "error", "error": error, "observation_id": observation_id}

    async def call(self, name, args):
        started = self.clock()
        requested_ns = time.time_ns()
        call_id = uuid.uuid4().hex if isinstance(name, str) and name in JOURNALED_TOOLS else None
        if call_id is not None:
            self.emit("tool.started", call_id=call_id, tool=name, arguments=args)
        images = []
        try:
            handler = validate(name, args)
            result = await getattr(self, handler)(**args)
            if handler == "observe":
                data, images = result
                if self.archive_observations:
                    archive = await self.archive_information(args, data, images, requested_ns)
                    if archive is not None:
                        data = {**data, "information_archive": archive}
            else:
                data = result
        except Exception as exc:
            data = failure(str(exc).split("\n")[0][:500])
        data = {**data, "elapsed_ms": round((self.clock() - started) * 1000, 2)}
        if call_id is not None:
            request_id = data.get("request_id")
            correlation = {"request_id": request_id} if isinstance(request_id, str) and request_id else {}
            self.emit("tool.completed", call_id=call_id, tool=name, result=data, image_count=len(images),
                      images=[{"source": frame.get("source"), "mime_type": frame.get("mime_type")} for frame in images],
                      elapsed_ms=data["elapsed_ms"], **correlation)
        return data, images

    async def close(self, cancel=True):
        try:
            if cancel:
                result = await self.stop("codex_connection_closed")
                self.emit("runtime.shutdown_stop", result=result)
            if self.depth is not None:
                self.depth.close()
        finally:
            if self.journal is not None:
                try:
                    await asyncio.to_thread(self.journal.close, timeout=2)
                except Exception:
                    pass
