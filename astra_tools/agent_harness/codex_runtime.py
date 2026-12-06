"""The LightNav tool runtime owns receipts and sends requests to the ROS bridge."""

import asyncio
import copy
from contextvars import ContextVar
import json
import os
import time
import uuid

from .codex_tools import ACTIVE_POCKET_CAMERA, validate
from .config import RGB_CAMERA_OPERATIONS, bridge_endpoint
from .decision_journal import DecisionJournal, safe_emit, safe_emit_with_images
from .model_projection import compact_codex_result


JOURNALED_TOOLS = frozenset({"navigation_observe", "navigation_submit", "navigation_query",
                             "navigation_status", "navigation_stop"})
_CALL_ID = ContextVar("navigation_call_id", default=None)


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
        self.task_started_at_ns = saved.get("task_started_at_ns") or time.time_ns()
        self.archive_model = {"doubao_realtime": "doubao", "lightnav_console": "lightnav",
                              "netnav_cli": "lightnav"}.get(source, "codex")
        self.dispatched = saved.get("dispatched", False)
        self.motion_lock = asyncio.Lock()
        self.depth = None
        self.journal = journal if journal_enabled else None
        if journal_enabled and self.journal is None and request is None:
            try:
                component = "codex_tools" if self.archive_model == "codex" else source
                self.journal = DecisionJournal(component, archive_model=self.archive_model)
            except Exception:
                pass
        self.emit("runtime.started", restored=bool(saved))

    def emit(self, event, **fields):
        context = {**fields, **self.task_context(), "backend": self.backend, "archive_model": self.archive_model}
        safe_emit(self.journal, event, **context)

    def task_context(self):
        return {"task_id": self.task_id, "task_started_at_ns": self.task_started_at_ns,
                "owner_id": self.owner, "source": self.source}

    def export(self):
        return {"version": 1, "backend": self.backend, "owner": self.owner,
                "task_id": self.task_id, "task_started_at_ns": self.task_started_at_ns,
                "dispatched": self.dispatched}

    async def rpc(self, payload, timeout_ms=4500):
        try:
            if isinstance(payload, str):
                payload = {"op": payload}
            payload = {**payload, **self.task_context()}
            call_id = _CALL_ID.get()
            if call_id is not None:
                payload["call_id"] = call_id
            return await asyncio.to_thread(self.request, payload, timeout_ms)
        except Exception as error:
            return failure("bridge_exception", detail=str(error), transport_unknown=True)

    async def status(self):
        result = await self.rpc({"op": "lightnav_status"}, 800)
        return {**result, "backend": self.backend}

    async def observation(self, source, *, media=False):
        if source == "depth":
            from .codex_depth import CodexDepthReader
            if self.depth is None:
                self.depth = CodexDepthReader()
            return await self.depth.read()
        command = (ACTIVE_POCKET_CAMERA + "_state" if source == "camera_state"
                   else RGB_CAMERA_OPERATIONS[source])
        payload = {"op": command, "media": True} if media else command
        reply = dict(await self.rpc(payload, 1500))
        if not media and reply.get("error") in ("unknown request", "unknown_operation"):
            # A tool client can start before the deployed bridge has been upgraded.
            try:
                reply = dict(await asyncio.to_thread(self.request, command, 1500))
            except Exception:
                pass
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

    async def navigate(self, instruction, observation_tokens=None, observation_token=None):
        tokens = observation_tokens if observation_tokens is not None else [observation_token]
        return await self._dispatch_motion("lightnav_navigate", instruction=instruction, observation_tokens=tokens)

    async def netnav_submit(self, instruction, *, call_id=None, **selection):
        return await self._dispatch_motion("netnav_navigate", instruction=instruction, call_id=call_id, **selection)

    async def netnav_preview(self, instruction, *, frames, call_id=None):
        payload = {"op": "netnav_preview", "instruction": instruction, "frames": frames}
        if call_id is not None:
            payload["call_id"] = call_id
        return await self.rpc(payload, timeout_ms=60_000)

    async def netnav_turn(self, angle_deg, *, call_id=None):
        return await self._dispatch_motion("netnav_turn", angle_deg=angle_deg, call_id=call_id)

    async def _dispatch_motion(self, operation, *, call_id=None, **arguments):
        payload = {"op": operation, "owner_id": self.owner, **arguments}
        if call_id is not None:
            payload["call_id"] = call_id
        async with self.motion_lock:
            previous_dispatch = self.dispatched
            self.dispatched = True
            self.checkpoint(self.export())
            dispatch = asyncio.create_task(self.rpc(payload))
            try:
                result = await asyncio.shield(dispatch)
            except asyncio.CancelledError:
                # Keep a concurrent stop behind this write in the bridge command lane.
                await dispatch
                raise
            if result.get("transport_unknown"):
                result["command_outcome_unknown"] = True
            elif not result.get("accepted") and not result.get("command_outcome_unknown"):
                self.dispatched = previous_dispatch
                self.checkpoint(self.export())
            return result

    async def query(self, request_id, *, quiet=False):
        payload = {"op": "lightnav_query", "owner_id": self.owner, "request_id": request_id}
        if quiet:
            payload["quiet"] = True
        return await self.rpc(payload, 800)

    async def stop(self, reason, *, close_session=False):
        async with self.motion_lock:
            if not self.dispatched:
                return {"ok": True, "cancelled": False, "reason": "no_session_motion", "scope": "this_session"}
            payload = {"op": "lightnav_stop", "owner_id": self.owner, "reason": reason}
            if close_session:
                payload["close_session"] = True
            result = await self.rpc(payload)
            if result.get("ok"):
                self.dispatched = False
                self.checkpoint(self.export())
            elif result.get("transport_unknown"):
                result["command_outcome_unknown"] = True
            return {**result, "scope": "this_session"}

    async def archive_information(self, args, data, images, requested_ns):
        selected = [{**frame, "image_index": index} for index, frame in enumerate(images)
                    if frame.get("mime_type") in ("image/jpeg", "image/png")]
        if not selected:
            return None
        observation_id = uuid.uuid4().hex
        try:
            reply = await asyncio.wait_for(self.rpc({
                "op": "archive_information", "observation_id": observation_id,
                "archive_model": self.archive_model, "tool": "navigation_observe",
                "arguments": copy.deepcopy(args), "result": copy.deepcopy(data),
                "requested_ns": requested_ns, "returned_ns": max(requested_ns, time.time_ns()),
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

    def _complete_call(self, name, args, data, images, context, returned_ns):
        request_id = data.get("request_id") or (args.get("request_id") if isinstance(args, dict) else None)
        if isinstance(request_id, str) and request_id:
            context["request_id"] = request_id
        fields = {**context, "tool": name, "result": data, "returned_ns": returned_ns,
                  "elapsed_ms": data["elapsed_ms"], "image_count": len(images),
                  "image_sources": [frame.get("source") for frame in images],
                  "image_metadata": [{"source": frame.get("source"), "mime_type": frame.get("mime_type"),
                                       "image_index": index} for index, frame in enumerate(images)]}
        if self.source == "astra_mcp" and name == "navigation_observe":
            projected = compact_codex_result(name, data)
            if projected != data:
                fields["returned_result"] = projected
        archive = data.get("information_archive") or {}
        if not images or archive.get("status") in ("queued", "saved"):
            self.emit("tool.completed", **fields)
            return
        # The direct terminal and a failed information enqueue still keep the exact returned frames.
        safe_emit_with_images(self.journal, "tool.completed", tuple(frame["data"] for frame in images),
                              **self.task_context(),
                              backend=self.backend, archive_model=self.archive_model,
                              image_mime_types=tuple(frame["mime_type"] for frame in images), **fields)

    async def call(self, name, args, *, input_id=None):
        started = self.clock()
        requested_ns = time.time_ns()
        call_id = uuid.uuid4().hex if isinstance(name, str) and name in JOURNALED_TOOLS else None
        trace = _CALL_ID.set(call_id)
        context = {"call_id": call_id, "requested_ns": requested_ns}
        if input_id is not None:
            context["input_id"] = input_id
        if call_id is not None:
            self.emit("tool.started", tool=name, arguments=args, **context)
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
        except asyncio.CancelledError:
            if call_id is not None:
                self.emit("tool.cancelled", tool=name, elapsed_ms=round((self.clock() - started) * 1000, 2),
                          **context)
            raise
        except Exception as exc:
            data = failure(str(exc).split("\n")[0][:500])
        finally:
            _CALL_ID.reset(trace)
        data = {**data, "elapsed_ms": round((self.clock() - started) * 1000, 2)}
        if call_id is not None and self.journal is not None:
            try:
                self._complete_call(name, args, data, images, context, time.time_ns())
            except Exception as exc:
                self.emit("tool.archive_error", tool=name, error=type(exc).__name__, **context)
        return data, images

    async def close(self, cancel=True):
        try:
            if cancel:
                result = await self.stop("codex_connection_closed", close_session=True)
                self.emit("runtime.shutdown_stop", result=result)
            if self.depth is not None:
                self.depth.close()
        finally:
            if self.journal is not None:
                try:
                    await asyncio.to_thread(self.journal.close, timeout=2)
                except Exception:
                    pass
