"""Task-local autonomous navigation orchestration; no camera or motor drivers."""
from __future__ import annotations

import asyncio
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import time
from typing import Any

from agents import RunHooks, ToolsToFinalOutputResult
from agents.mcp import MCPServerStdio
from mcp.types import CallToolResult, TextContent

from .navigation import phone_image_from_calls, save_phone_history
from .runtime_policy import INFORMATION_BATCH_LIMIT, MODEL_REQUEST_LIMIT
from .task_references import reference_index
from .image_context import (business_arguments, decorate_tool, end_image_round,
                            record_image_response, register_tool_images, request_image_bindings)
from .vln_stick import bridge_request
from .tool_manual_context import attach_tool_manual
from .model_projection import compact_memory_overview, compact_navigation_state
from .legacy_api_contract import tool_description


TERMINAL_TOOLS = {"set_lidar_goal", "step", "finish_navigation", "answer_user"}
REMOTE_STOPS = {"estop", "remote_override", "remote_buttons", "remote_unavailable"}
KNOWN_REJECTIONS = REMOTE_STOPS | {"phone_stale", "image_stale", "livox_stale",
                                   "non-finite stick command", "invalid stick limits"}
DISABLED_MODEL_TOOLS = {
    "observe_phone_gps", "robot_goal_pixel", "set_lidar_goal_pixel",
    "observe_pocket3_image", "observe_pocket3_image_hd", "observe_pocket3_state",
    "observe_pocket3_at", "set_pocket3_control", "robot_camera",
}
DISABLED_MODEL_SOURCES = {"pocket3", "pocket3_hd", "camera_state",
                          "map_grid", "map_local", "map_overview", "gps"}


def exploration_hint(batch_limit: int, backend: str = "direct") -> str:
    return f"本轮{batch_limit}批获取信息额度已用尽；后端={backend}；可获取信息=否。"


EXPLORATION_HINT = exploration_hint(INFORMATION_BATCH_LIMIT)


def leaf(name: str) -> str:
    return name.replace(":", ".").replace("/", ".").split(".")[-1]


def plain(value):
    """Preserve public structured values without repr/truncation or hidden reasoning."""
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    if hasattr(value, "model_dump"):
        return plain(value.model_dump(mode="json", by_alias=True))
    if isinstance(value, dict):
        if value.get("type") == "reasoning":
            return {"type": "reasoning", "summary": plain(value.get("summary", []))}
        return {str(key): plain(child) for key, child in value.items()
                if key not in {"encrypted_content", "reasoning_content"}}
    if isinstance(value, (list, tuple)):
        return [plain(child) for child in value]
    if hasattr(value, "__dict__"):
        return plain(vars(value))
    raise TypeError("Unsupported public record value: " + type(value).__name__)


def json_text(value) -> str:
    return json.dumps(plain(value), ensure_ascii=False, separators=(",", ":"), allow_nan=False)


def _arguments(value) -> dict:
    if isinstance(value, str):
        try:
            value = json.loads(value)
        except (TypeError, ValueError):
            return {}
    return value if isinstance(value, dict) else {}


def payload(value) -> dict:
    """Find JSON metadata in either native MCP or SDK-normalized output."""
    value = plain(value)
    if isinstance(value, str):
        try:
            return payload(json.loads(value))
        except (ValueError, TypeError):
            return {}
    if isinstance(value, dict):
        if any(key in value for key in ("ok", "accepted", "finished")):
            return value
        for key in ("structuredContent", "text", "content", "output"):
            result = payload(value.get(key))
            if result:
                return result
    elif isinstance(value, list):
        for part in value:
            result = payload(part)
            if result:
                return result
    return {}


def error_result(code: str, message: str) -> CallToolResult:
    return CallToolResult(isError=True, content=[TextContent(type="text", text=json.dumps(
        {"ok": False, "accepted": False, "error": code, "message": message}, ensure_ascii=False))])


@dataclass
class Permit:
    call_id: str
    name: str
    arguments: dict
    batch: int | None
    error: str | None = None
    consumed: bool = False


@dataclass
class RoundContext:
    cycle: int
    goal: str
    store: Any
    own_prompt: str
    deadline: float
    history_dir: Path | None = None
    autonomous: bool = True
    batch_limit: int = INFORMATION_BATCH_LIMIT
    model_limit: int = MODEL_REQUEST_LIMIT
    batches_used: int = 0
    model_requests: int = 0
    permits: list[Permit] = field(default_factory=list)
    batch_calls: list[dict] = field(default_factory=list)
    prompt_record_ids: list[str] = field(default_factory=list)
    model_record_ids: list[str] = field(default_factory=list)
    tool_schemas: dict[str, dict] = field(default_factory=dict)
    terminal_result: dict | None = None
    final_record_id: str | None = None
    final_text: str = ""
    initial_input: list = field(default_factory=list)
    trace_written: bool = False
    memory_wire_records: dict[str, str] = field(default_factory=dict)
    step_dispatched: bool = False
    motion_backend: str = "direct"
    lidar_client: Any = None
    lidar_binding: dict = field(default_factory=dict)
    transient_failures: int = 0
    retry_input: list | None = None
    manuals: Any = None
    pending_tool_manuals: dict = field(default_factory=dict)

    @property
    def remaining_model_requests(self) -> int:
        return max(0, self.model_limit - (self.model_requests - self.transient_failures))

    @property
    def can_observe(self) -> bool:
        return self.batches_used < self.batch_limit and self.remaining_model_requests > 1

    def budget_text(self) -> str:
        information = (f"本轮{self.batch_limit}批获取信息额度已用尽"
                       if self.batches_used >= self.batch_limit else
                       f"本轮已获取 {self.batches_used}/{self.batch_limit} 批信息")
        return (f"{information}；剩余 {self.remaining_model_requests} 次推理（含本次）；"
                f"后端={self.motion_backend}；"
                f"最后一次推理={'是' if self.remaining_model_requests <= 1 else '否'}；"
                f"可获取信息={'是' if self.can_observe else '否'}。")

    def authorize(self, output) -> None:
        calls = []
        for item in plain(output):
            if isinstance(item, dict) and item.get("type") == "function_call":
                calls.append(item)
        names = [leaf(str(item.get("name", ""))) for item in calls]
        invalid_mix = any(name in TERMINAL_TOOLS for name in names) and len(calls) != 1
        batch = None
        error = None
        if self.terminal_result is not None:
            error = "round_already_ended"
        elif invalid_mix:
            error = "mixed_action_batch"
        elif calls and not any(name in TERMINAL_TOOLS for name in names):
            if self.remaining_model_requests <= 0:
                error = "final_decision_required"
            elif self.batches_used >= self.batch_limit:
                error = "observation_budget_exhausted"
            else:
                self.batches_used += 1
                batch = self.batches_used
        self.permits = []
        for index, item in enumerate(calls):
            call_id = str(item.get("call_id") or f"request_{self.model_requests}_call_{index}")
            name = leaf(str(item.get("name", "")))
            args = business_arguments(_arguments(item.get("arguments")))
            permit = Permit(call_id, name, args, batch, error)
            self.permits.append(permit)
            record_id = self.store.add_record("tool_call", item, cycle=self.cycle,
                                             source=name, batch=batch, call_id=call_id)
            self.batch_calls.append({"call_id": call_id, "name": name, "arguments": args,
                                     "response_order": index,
                                     "batch": batch, "model_request": self.model_requests, "record_id": record_id,
                                     "result_record_id": None, "output": None,
                                     "dispatch_error": error})

    def take_permit(self, name: str, args: dict) -> Permit | None:
        for permit in self.permits:
            if not permit.consumed and permit.name == leaf(name) and permit.arguments == args:
                permit.consumed = True
                return permit
        return None

    def finish(self, kind: str, arguments: dict, receipt: dict) -> None:
        if self.terminal_result is not None:
            return
        end_image_round(self, kind)
        self.terminal_result = {
            "kind": kind, "cycle": self.cycle, "batches_used": self.batches_used,
            "model_requests": self.model_requests,
            "reason": str(arguments.get("reason") or receipt.get("reason") or receipt.get("error") or ""),
            "arguments": plain(arguments), "receipt": plain(receipt),
        }
        self.final_text = json_text(self.terminal_result)
        self.final_record_id = self.store.add_record("round_result", self.final_text,
                                                   cycle=self.cycle, source=kind)


def initial_context(goal: str, cycle: int, store, previous_prompt: str | None,
                    recent_results: list[str], references=None, motion_backend="direct", navigation_state=None) -> tuple[RoundContext, list[dict]]:
    """Select raw units once; do not recursively embed earlier assembled inputs."""
    own = (f"用户请求：{goal}\n当前第 {cycle} 轮；本轮获取信息预算为 0/{INFORMATION_BATCH_LIMIT} 批。\n"
           "当前任务记忆目录（仅元数据，不是历史内容摘要）：\n" + json_text(compact_memory_overview(store.overview())))
    if references:
        indexes = reference_index(references, store=store)
        # This is the immutable round prompt. Current label pointers are
        # injected per request, otherwise an early label would remain stale.
        for entry in indexes:
            entry.pop("latest_annotation", None)
        own += ("\n[本会话任务参考图索引]\n" + json_text(indexes)
                + "\n参考图是用户资料；说明是模型生成的任务解读。"
                  "\n[/本会话任务参考图索引]")
    if motion_backend == "lidar":
        compact = compact_navigation_state(navigation_state or {})
        own += "\n[当前雷达导航状态]\n" + json_text(compact)
    context = RoundContext(cycle, goal, store, own, deadline=math.inf, motion_backend=motion_backend)
    if motion_backend == "lidar" and navigation_state:
        context.lidar_binding = {key: navigation_state.get(key) for key in ("map_session_id", "control_epoch")}
    context.image_reference_ids = [reference.image_id for reference in references] if references else []
    context.prompt_record_ids.append(store.add_record("round_prompt", own, cycle=cycle, source="navigation"))
    messages = []
    if previous_prompt is not None:
        messages.append({"role": "user", "content": "[上一轮自身新增提示词原文；仅作历史]\n" + previous_prompt})
    for index, result in enumerate(recent_results[-2:]):
        old_cycle = cycle - len(recent_results[-2:]) + index
        messages.append({"role": "user", "content": f"[第 {old_cycle} 轮最终结果原文]\n" + result})
    messages.append({"role": "user", "content": own})
    context.initial_input = messages
    return context, messages


class ManualControlPause(Exception):
    pass


class NavigationHooks(RunHooks):
    async def on_llm_start(self, context, agent, system_prompt, input_items) -> None:
        state = context.context
        if state.model_requests - state.transient_failures >= state.model_limit:
            raise RuntimeError("本轮信息/动作协议重试达到模型请求上限；没有刷新获取预算")
        if time.monotonic() >= state.deadline:
            raise TimeoutError("导航超过总时长上限")
        if state.lidar_client is not None:
            status = await state.lidar_client.state()
            if status.get("manual_latched") or status.get("remote_active") or status.get("operator_paused"):
                raise ManualControlPause("手柄输入或显式暂停中；本轮决策作废")
            binding = {key: status.get(key) for key in ("map_session_id", "control_epoch")}
            state.lidar_binding = binding
        state.model_requests += 1
        import copy
        state.retry_input = copy.deepcopy(input_items)
        recorded_input = plain(input_items)
        for item in recorded_input:
            if not isinstance(item, dict) or item.get("type") != "function_call_output":
                continue
            call_id = item.get("call_id")
            call = next((call for call in state.batch_calls if call["call_id"] == call_id
                         and call["name"].startswith("memory_") and call.get("result_record_id")), None)
            if call is None or "output" not in item:
                continue
            wire_id = state.memory_wire_records.get(call_id)
            if wire_id is None:
                wire_id = state.store.add_record("memory_wire_output", item["output"], cycle=state.cycle,
                    source=call["name"], batch=call["batch"], call_id=call_id, refs=[call["result_record_id"]])
                state.memory_wire_records[call_id] = wire_id
            item["output"] = {"type": "memory_wire_ref", "record_id": wire_id}
        record_id = state.store.add_record("model_request", {
            "system_prompt": system_prompt, "input_items": recorded_input,
            "tools": list(state.tool_schemas.values()), "model": str(agent.model),
            "model_settings": plain(agent.model_settings.to_json_dict()),
            "model_request": state.model_requests, "batches_used": state.batches_used,
        }, cycle=state.cycle, source="model", refs=list(state.memory_wire_records.values()),
            image_bindings=request_image_bindings(state))
        state.prompt_record_ids.append(record_id)

    async def on_llm_end(self, context, agent, response) -> None:
        state = context.context
        record_id = state.store.add_record("model_response", {
            "output": plain(response.output), "usage": plain(getattr(response, "usage", None)),
            "response_id": getattr(response, "response_id", None),
            "model_request": state.model_requests,
        }, cycle=state.cycle, source="model")
        state.model_record_ids.append(record_id)
        record_image_response(state, plain(response.output), record_id)
        state.authorize(response.output)


def terminal_output(context, tool_results) -> ToolsToFinalOutputResult:
    state = context.context
    if state.terminal_result is not None:
        return ToolsToFinalOutputResult(True, state.final_text)
    return ToolsToFinalOutputResult(False, None)


class GuardedMCPServer(MCPServerStdio):
    """Runtime permissions live in the application, never only in prompt prose."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.round_context: RoundContext | None = None

    def bind(self, state: RoundContext) -> None:
        self.round_context = state

    async def list_tools(self, run_context=None, agent=None):
        tools = await super().list_tools(run_context, agent)
        tools = [tool for tool in tools if leaf(tool.name) not in DISABLED_MODEL_TOOLS]
        # Cached legacy schemas must not re-expose Pocket through the generic
        # observation tool. Clone only modified schemas; never mutate transport
        # caches or silently weaken unrelated backend constraints.
        visible_tools = []
        hidden_source_tools = set()
        for tool in tools:
            name = leaf(tool.name)
            if name == "robot_observe":
                schema = getattr(tool, "input_schema", None)
                if schema is None:
                    schema = tool.inputSchema
                sources = schema.get("properties", {}).get("sources", {}).get("items", {}).get("enum")
                if isinstance(sources, list):
                    allowed = [source for source in sources
                               if not isinstance(source, str) or source not in DISABLED_MODEL_SOURCES]
                    if not allowed:
                        hidden_source_tools.add(tool.name)
                        continue
                    if allowed != sources:
                        tool = tool.model_copy(deep=True)
                        schema = getattr(tool, "input_schema", None)
                        if schema is None:
                            schema = tool.inputSchema
                        schema["properties"]["sources"]["items"]["enum"] = allowed
            # Legacy catalogues may advertise old grid views. Only the fused
            # observation is supported; retain all unrelated schema constraints.
            elif name == "observe_lidar":
                tool = tool.model_copy(deep=True)
                schema = getattr(tool, "input_schema", None)
                if schema is None:
                    schema = tool.inputSchema
                properties = schema.setdefault("properties", {})
                properties.setdefault("include_image", {"type": "boolean"})["default"] = False
                view = properties.setdefault("view", {"type": "string"})
                view.update(type="string", enum=["fused"], default="fused")
                tool.description = tool_description("observe_lidar")
            visible_tools.append(tool)
        tools = visible_tools
        state = self.round_context
        if state is None:
            return tools
        for name in hidden_source_tools:
            state.tool_schemas.pop(name, None)
        tools = [tool for tool in tools if leaf(tool.name) != "observe_livox"
                 and (leaf(tool.name) in TERMINAL_TOOLS or state.can_observe)]
        has_images = bool(getattr(state, "image_pending", ()) or getattr(state, "image_next_reuse_ids", ()))
        tools = [decorate_tool(tool, include_image_context=has_images) for tool in tools]
        if state.manuals is not None:
            for tool in tools:
                try:
                    tool.description = state.manuals.library.short_description(leaf(tool.name))
                except KeyError:
                    # New/unregistered tools keep their existing truthful schema
                    # and description until a shared manual is supplied.
                    pass
        # SDK re-fetches this list for every model request. Only exposed schemas
        # are archived in that request, including the exhausted-budget case.
        for tool in tools:
            state.tool_schemas[tool.name] = {key: value for key, value in plain(tool).items()
                                           if key in {"name", "description", "inputSchema"}}
        state.tool_schemas = {name: tool for name, tool in state.tool_schemas.items()
                              if leaf(name) not in DISABLED_MODEL_TOOLS}
        if not state.can_observe:
            state.tool_schemas = {name: tool for name, tool in state.tool_schemas.items()
                                  if leaf(name) in TERMINAL_TOOLS}
        return tools

    async def _backend_call(self, name, arguments, meta=None):
        return await super().call_tool(name, arguments, meta=meta)

    async def _unknown_step(self, state: RoundContext, arguments: dict, error: str) -> None:
        # Status reconciliation is local execution bookkeeping, not a new model
        # observation. An ambiguous command is never retried or called accepted.
        try:
            status = await asyncio.to_thread(bridge_request, {"op": "status"})
        except Exception as exc:
            status = {"ok": False, "error": type(exc).__name__ + ": " + str(exc)}
        state.finish("error", arguments, {"ok": False, "error": error,
                     "command_outcome_unknown": True, "reconciliation": status})

    async def call_tool(self, tool_name, arguments, meta=None):
        name = leaf(tool_name)
        if name in DISABLED_MODEL_TOOLS:
            return error_result("tool_temporarily_unavailable", "该模型工具暂不可用")
        if name == "robot_observe":
            sensor_args = business_arguments(arguments or {})
            sources = sensor_args.get("sources", ()) if isinstance(sensor_args, dict) else ()
            if isinstance(sources, str):
                sources = [sources]
            if (isinstance(sources, (list, tuple)) and any(
                    isinstance(source, str) and source in DISABLED_MODEL_SOURCES for source in sources)):
                return error_result("source_temporarily_unavailable", "该模型观测来源暂不可用")
        if name == "observe_lidar":
            sensor_args = business_arguments(arguments or {})
            if (not isinstance(sensor_args, dict)
                    or not isinstance(sensor_args.get("include_image", False), bool)
                    or sensor_args.get("view", "fused") != "fused"):
                return error_result("invalid_lidar_observation_arguments", "仅支持融合雷达图或状态观测")
        state = self.round_context
        if state is None:
            return await self._backend_call(tool_name, arguments, meta)
        args = business_arguments(arguments or {})
        permit = state.take_permit(tool_name, args)
        if permit is None:
            return error_result("tool_call_not_authorized", "本次调用没有当前模型响应的执行许可")
        call = next(item for item in reversed(state.batch_calls) if item["call_id"] == permit.call_id)
        started = time.monotonic()
        attempted = False
        if permit.error:
            hint = state.budget_text() if permit.error in {"observation_budget_exhausted", "final_decision_required"} else (
                "每次响应只能是一批信息工具，或一个step/finish_navigation/answer_user；本批未执行任何工具。")
            result = error_result(permit.error, hint)
        elif state.terminal_result is not None:
            result = error_result("round_already_ended", "本轮已经结束")
        elif time.monotonic() >= state.deadline:
            result = error_result("navigation_deadline", "导航已超过总时长上限")
            state.finish("error", args, payload(result))
        else:
            try:
                attempted = True
                if permit.name == "step":
                    state.step_dispatched = True
                if permit.name == "set_lidar_goal" and state.lidar_client is not None:
                    receipt = await state.lidar_client.submit_wait(args, state.lidar_binding, state.deadline,
                        on_event=lambda value: state.store.add_record("goal_reconciliation", value,
                            cycle=state.cycle, source="lidar", call_id=permit.call_id))
                    result = CallToolResult(content=[TextContent(type="text", text=json.dumps(receipt, ensure_ascii=False))],
                                            isError=not bool(receipt.get("ok")))
                elif permit.name in {"finish_navigation", "answer_user"} and state.lidar_client is not None:
                    status = await state.lidar_client.state()
                    if status.get("manual_latched") or status.get("remote_active") or status.get("operator_paused"):
                        result = error_result("manual_takeover", "手柄或显式暂停生效；本轮结论作废，重新规划")
                        state.finish("interrupted", args, payload(result))
                    else:
                        result = await self._backend_call(tool_name, args, meta)
                else:
                    result = await self._backend_call(tool_name, args, meta)
            except asyncio.CancelledError:
                state.store.add_record("tool_cancelled", {"command_outcome_unknown": permit.name == "step"},
                                       cycle=state.cycle, source=permit.name, batch=permit.batch,
                                       call_id=permit.call_id)
                raise
            except Exception as exc:
                result = error_result("tool_transport_error", type(exc).__name__ + ": " + str(exc))
        data = payload(result)
        if attempted:
            # Documentation accompanies the real outcome. It never grants
            # permission, changes command acceptance, or adds an observation.
            result = attach_tool_manual(result, permit.name, state)
        call["seconds"] = max(0.0, time.monotonic() - started)
        call["output"] = plain(result)
        record_content, refs = call["output"], None
        if permit.name == "memory_read" and data.get("ok"):
            # The original page is reconstructed by its source and offsets,
            # instead of indexing another expanded copy of old history.
            record_content = {"query": args, "result_metadata": {k: v for k, v in data.items() if k != "text"},
                              "text_reference": {"record_id": args.get("record_id"),
                                                 "offset": data.get("offset", args.get("offset", 0)),
                                                 "length": len(data.get("text", ""))}}
            refs = [args["record_id"]]
        elif permit.name == "memory_read_image" and data.get("ok"):
            record_content = {"query": args, "image_reference": args.get("image_id"), "metadata": data}
            refs = [args["image_id"]]
        call["result_record_id"] = state.store.add_record(
            "memory_access" if permit.name.startswith("memory_") else "tool_result", record_content,
            cycle=state.cycle, source=permit.name, batch=permit.batch, call_id=permit.call_id, refs=refs)
        result = register_tool_images(state, call, result, data)
        if permit.name == "observe_phone_image" and data.get("ok") and state.history_dir is not None:
            try:
                image_ids = state.store.get_record(call["result_record_id"]).get("image_ids", [])
                if image_ids:
                    _, image_bytes = state.store.get_image(image_ids[-1])
                    state.history_dir.mkdir(parents=True, exist_ok=True)
                    (state.history_dir / f"{state.cycle}.jpg").write_bytes(image_bytes)
                else:
                    image = phone_image_from_calls([(permit.name, result)])
                    if image:
                        save_phone_history(state.history_dir, state.cycle, image)
            except OSError as exc:
                state.store.add_record("legacy_history_error", str(exc), cycle=state.cycle, source=permit.name)
        if not permit.error and permit.name == "set_lidar_goal":
            if data.get("ok") is True and data.get("accepted") is True:
                state.finish("goal", args, data)
            elif data.get("error") == "control_changed":
                state.finish("interrupted", args, data)
            elif data.get("error") == "navigation_deadline":
                state.finish("error", args, data)
        elif not permit.error and permit.name == "step":
            if data.get("ok") is True and data.get("accepted") is True:
                state.finish("step", args, data)
            elif data.get("error") in REMOTE_STOPS:
                state.finish("error", args, data)
            elif data.get("error") not in KNOWN_REJECTIONS:
                await self._unknown_step(state, args, str(data.get("error") or "unknown_step_receipt"))
        elif not permit.error and permit.name == "finish_navigation" and data.get("ok") and data.get("finished"):
            state.finish("finish", args, data)
        elif not permit.error and permit.name == "answer_user" and data.get("ok") and data.get("answered"):
            state.finish("answer", args, data)
        return result


def remaining_wait(receipt: dict, settle_s: float = .4, now: float | None = None) -> float:
    now = time.monotonic() if now is None else now
    deadline = receipt.get("deadline_monotonic_s")
    if isinstance(deadline, (int, float)) and not isinstance(deadline, bool) and math.isfinite(deadline) and deadline >= 0:
        return max(0.0, deadline + settle_s - now)
    duration = receipt.get("duration_s", 0)
    if isinstance(duration, (int, float)) and math.isfinite(duration) and duration >= 0:
        return duration + settle_s
    return settle_s
