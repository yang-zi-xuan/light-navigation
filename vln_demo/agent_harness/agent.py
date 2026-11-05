from __future__ import annotations
import asyncio
import itertools
import math
import json
import os
import socket
import sys
import time
from pathlib import Path
from contextlib import AsyncExitStack
from .config import Settings

# Paste your OpenAI API key here. Keep this file out of public repositories.
OPENAI_API_KEY = os.getenv("OPENAI_API_KEY", "")

# The sensor MCP subprocess does not need the API key, so build its environment
# before exporting the key for the Agents SDK.
MCP_ENV = {key: value for key, value in os.environ.items() if key != "OPENAI_API_KEY"}
if OPENAI_API_KEY and OPENAI_API_KEY != "PASTE_YOUR_OPENAI_API_KEY_HERE":
    os.environ["OPENAI_API_KEY"] = OPENAI_API_KEY


def _bypass_proxy(host: str) -> None:
    for key in ("no_proxy", "NO_PROXY"):
        current = [item.strip() for item in os.environ.get(key, "").split(",") if item.strip()]
        if host not in current:
            current.append(host)
        os.environ[key] = ",".join(current)


def _configure_openai_egress() -> None:
    """Reach the configured API host.

    httpx2 treats ALL_PROXY=socks5 as a SOCKS mount and refuses to start unless
    socksio is installed. api.openai.com is blocked on this robot, so that host
    goes through the local mihomo HTTP proxy. The configured MaaS gateway is
    reachable directly, so keep it out of the proxy.
    """
    for key in ("all_proxy", "ALL_PROXY"):
        if os.environ.get(key, "").lower().startswith("socks"):
            try:
                import socksio  # noqa: F401
            except ImportError:
                os.environ.pop("all_proxy", None)
                os.environ.pop("ALL_PROXY", None)
            break

    base_url = os.environ.get("OPENAI_BASE_URL", "")
    host = base_url.split("://", 1)[-1].split("/", 1)[0].split("@")[-1]
    if host and not host.endswith("openai.com"):
        _bypass_proxy(host)
        return

    if any(os.environ.get(name) for name in ("HTTPS_PROXY", "https_proxy")):
        return

    proxy = os.environ.get("VLN_OPENAI_PROXY", "http://127.0.0.1:7890")
    if not proxy:
        return
    host_port = proxy.split("://", 1)[-1].split("/", 1)[0]
    host, separator, port_text = host_port.rpartition(":")
    if not separator:
        return
    try:
        port = int(port_text)
        with socket.create_connection((host or "127.0.0.1", port), timeout=0.3):
            pass
    except OSError:
        print(
            "OpenAI API is not directly reachable and no HTTP proxy is listening. "
            "Start mihomo or set https_proxy.",
            file=sys.stderr,
        )
        return

    for name in ("http_proxy", "https_proxy", "HTTP_PROXY", "HTTPS_PROXY"):
        os.environ[name] = proxy
    print(f"OpenAI requests will use HTTP proxy {proxy}", file=sys.stderr)


_configure_openai_egress()

from agents import Agent, Runner, ModelSettings, RunConfig
from openai.types.shared import Reasoning
from agents.exceptions import MaxTurnsExceeded
from agents.mcp import MCPServerStdio
from .navigation import cycle_memory, output_text, parse_verdict, phone_image_from_calls, remembered_reason, save_phone_history, step_report_from_outputs
from .vln_stick import release_stick
from .pocket3_context import MOUNTING_CONTEXT
from .autonomous_prompt import NAV_INSTRUCTIONS, instructions_for_backend
from .lidar_client import LidarClient, transient_api_error
from .autonomous import GuardedMCPServer, NavigationHooks, initial_context, terminal_output, remaining_wait, ManualControlPause
from .memory_store import MemoryStore
from .prompt_library import ManualContext
from .task_references import (TaskReference, parse_task_input, parse_interactive_input,
                              import_references, understand_references, ensure_shared_directories)
from .image_context import filter_model_input, mark_image_request_failed, seed_reference_annotations
import uuid
from datetime import datetime
from dataclasses import dataclass, field

ROOT = Path(__file__).resolve().parents[1]

PHONE_MOUNTING_CONTEXT = """[胸部手机相机安装参考]
手机相机安装在机器人胸部，镜头正对机器人前方；相机离地约 1.05 米（用户提供的当前安装参考）。
胸前手机接近水平直视前方，主要观察机器人前方较宽的场景、目标、门口和通行方向；画面中心大致对应机身前方，仍受实际安装偏差和机身姿态影响。
observe_phone_image 和 observe_phone_image_hd 都来自这部胸部手机相机，共用上述安装位置、高度和朝向。
[/胸部手机相机安装参考]
[RealSense 安装与视野参考]
按用户说明的当前安装，RealSense 相机明显向下俯视，往往主要看到机器人脚前的一小块近地面，视野范围比较受限，对远处及较高目标的覆盖很有限。
observe_realsense_color 提供该机位的近处彩色外观，observe_d435 提供该机位的米制深度摘要与预览；适合查看脚前地面、台阶和局部地形。画面中没有远处目标不表示目标不存在，寻找前方或周围目标应结合胸前手机或 Pocket 3 视野。
center_m 只表示这台下俯相机中心像素的深度，常对应脚前地面或物体；不能把它当作机身水平正前方目标或侧向云台目标的距离。当前未给出精确安装俯角、视场角或外参，不能仅凭上述描述做精确坐标变换；重新安装或机身倾斜后要结合新图判断。
[/RealSense 安装与视野参考]"""
INSTRUCTIONS = NAV_INSTRUCTIONS  # Public compatibility alias; one active instruction set.



def _require_api_key() -> None:
    if not os.getenv("OPENAI_API_KEY"):
        raise RuntimeError("Set OPENAI_API_KEY in the local .env and use ./run_harness.sh, or export it in the environment.")


def _model_settings(settings: Settings, *, navigation: bool = False) -> ModelSettings:
    # This installed Agents SDK forwards service_tier through extra_args.
    # DeepSeek and Claude thinking use automatic tool selection.
    # OpenAI service tiers are not forwarded to these providers.
    # Preserve the original GPT settings while sharing compatibility rules
    # between reference initialization and every navigation request.
    model_name = str(getattr(settings, "model", "")).lower()
    is_deepseek = model_name.startswith("deepseek-")
    is_claude = model_name.startswith("claude-")
    automatic_tools = is_deepseek or is_claude
    return ModelSettings(parallel_tool_calls=True,
                         tool_choice=("auto" if automatic_tools else "required") if navigation else None,
                         reasoning=Reasoning(effort=settings.reasoning_effort) if getattr(settings, "reasoning_effort", None) else None,
                         extra_args={"service_tier": settings.service_tier} if settings.service_tier and not automatic_tools else None)



def _sensor_server(timeout: float, extra_env: dict | None = None) -> MCPServerStdio:
    env = dict(MCP_ENV)
    if extra_env:
        env.update(extra_env)
    env["VLN_POCKET3_DIRECTED_ONLY"] = "1"
    return GuardedMCPServer(
        name="VLN robot sensors",
        params={"command": sys.executable, "args": ["-m", "agent_harness.mcp_server"], "cwd": str(ROOT), "env": env},
        client_session_timeout_seconds=timeout,
        require_approval="never",
    )


def _step_server() -> MCPServerStdio:
    return GuardedMCPServer(
        name="VLN step",
        params={"command": sys.executable, "args": ["-m", "agent_harness.lidar_mcp" if os.getenv("VLN_MOTION_BACKEND", "lidar") == "lidar" else "agent_harness.step_server"], "cwd": str(ROOT), "env": MCP_ENV},
        client_session_timeout_seconds=30,
        require_approval="never",
    )


def _command_text(step) -> str:
    if step is None:
        return "没有发出摇杆"
    if not step.ok:
        return f"step 未被接受：{step.error}"
    if step.lx == step.ly == step.rx == 0:
        return f"静止观察：lx=0 ly=0 rx=0，保持 {step.duration_s:.1f} 秒（不计运动段）"
    return f"lx={step.lx:.2f} ly={step.ly:.2f} rx={step.rx:.2f}，保持 {step.duration_s:.1f} 秒"


def _decision_text(verdict: dict) -> str:
    if not any(verdict.get(key) for key in ("verdict", "place", "range", "reason")):
        return ""
    return json.dumps(
        {key: verdict.get(key, "") for key in ("verdict", "place", "range", "reason")},
        ensure_ascii=False,
        separators=(",", ":"),
    )


def _store_cycle_phone(directory: Path, cycle: int, image_url: str | None) -> bool:
    if image_url is None:
        return False
    try:
        return save_phone_history(directory, cycle, image_url) is not None
    except OSError as exc:
        print(f"[vln] 第 {cycle} 圈手机历史图保存失败：{type(exc).__name__}", file=sys.stderr, flush=True)
        return False


def _message_text(item) -> str:
    raw = getattr(item, "raw_item", None)
    content = getattr(raw, "content", None) if raw is not None else None
    if content is None and isinstance(raw, dict):
        content = raw.get("content")
    if not content:
        text = getattr(raw, "text", None)
        if text is None and isinstance(raw, dict):
            text = raw.get("text")
        return text or ""
    parts = []
    for part in content:
        if isinstance(part, str):
            parts.append(part)
            continue
        text = part.get("text") if isinstance(part, dict) else getattr(part, "text", None)
        if text:
            parts.append(text)
    return "".join(parts)


def _argument_reason(raw) -> str:
    args = raw.get("arguments") if isinstance(raw, dict) else getattr(raw, "arguments", None)
    if isinstance(args, str):
        try:
            args = json.loads(args)
        except json.JSONDecodeError:
            return ""
    if isinstance(args, dict):
        return str(args.get("reason") or "").strip()
    return ""


def _reason_events(result) -> list[tuple[str, str]]:
    events = []
    for item in result.new_items:
        kind = getattr(item, "type", None)
        if kind == "message_output_item":
            events.append(("message", _message_text(item)))
        elif kind == "tool_call_item":
            leaf = (item.tool_name or "").replace(":", ".").replace("/", ".").split(".")[-1]
            if leaf == "step":
                events.append(("step", _argument_reason(getattr(item, "raw_item", None))))
    return events


def _observe_calls(result) -> list[tuple[str, object]]:
    names: dict[str, str] = {}
    calls = []
    for item in result.new_items:
        kind = getattr(item, "type", None)
        if kind == "tool_call_item":
            call_id = item.call_id
            if call_id:
                names[call_id] = item.tool_name or ""
        elif kind == "tool_call_output_item":
            tool = names.get(item.call_id or "", "")
            calls.append((tool, item.output))
            calls.append((tool, getattr(item, "raw_item", None)))
    return calls


def _tool_outputs(result) -> list[tuple[str, str]]:
    names: dict[str, str] = {}
    output_items = []
    for item in result.new_items:
        kind = getattr(item, "type", None)
        if kind == "tool_call_item":
            call_id = item.call_id
            if call_id:
                names[call_id] = item.tool_name or ""
        elif kind == "tool_call_output_item":
            output_items.append(item)
    outputs = []
    for item in output_items:
        call_id = item.call_id
        outputs.append((names.get(call_id or "", ""), output_text(item.output)))
    return outputs


def _memory_server(store: MemoryStore) -> GuardedMCPServer:
    env = {**MCP_ENV, "VLN_MEMORY_DIR": str(store.directory), "VLN_MEMORY_TASK_ID": store.task_id}
    return GuardedMCPServer(
        name="VLN task memory",
        params={"command": sys.executable, "args": ["-m", "agent_harness.memory_mcp"], "cwd": str(ROOT), "env": env},
        client_session_timeout_seconds=30, cache_tools_list=True, require_approval="never",
    )


@dataclass
class ExecutionSession:
    """One interactive conversation shares one task-local raw memory namespace."""
    store: MemoryStore
    history_dir: Path
    previous_prompt: str | None = None
    recent_results: list[str] = field(default_factory=list)
    cycles: int = 0
    closed: bool = False
    references: list[TaskReference] = field(default_factory=list)
    manuals: ManualContext | None = None

    def remember(self, context) -> None:
        self.previous_prompt = context.own_prompt
        self.recent_results = (self.recent_results + [context.final_text])[-2:]
        self.cycles = context.cycle

    def close(self) -> None:
        if not self.closed:
            self.store.close()
            self.closed = True


def _new_session() -> ExecutionSession:
    run_dir = os.getenv("VLN_TRACE_RUN_DIR")
    trace_dir = Path(run_dir) if run_dir else (
        Path(os.getenv("VLN_TRACE_DIR", str(ROOT / "traces"))) /
        (datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:8]))
    task_id = "task_" + uuid.uuid4().hex
    settings = Settings()
    manuals = ManualContext() if getattr(settings, "prompt_docs_enabled", False) else None
    backend = getattr(settings, "motion_backend", "direct")
    global_prompt = (manuals.library.base_instructions(backend) if manuals is not None else
                     PHONE_MOUNTING_CONTEXT + "\n\n" + MOUNTING_CONTEXT + "\n\n" + instructions_for_backend(backend))
    store = MemoryStore(trace_dir / "memory" / task_id, task_id)
    store.add_record("global_prompt", global_prompt, source="assistant")
    return ExecutionSession(store, trace_dir / "history_phone_image" / task_id, manuals=manuals)


async def run_task(prompt: str, *, session: ExecutionSession | None = None, images: list[str] | None = None) -> str:
    _require_api_key()
    settings = Settings()
    backend = getattr(settings, "motion_backend", "direct")
    if backend not in {"lidar", "direct"}:
        raise ValueError("VLN_MOTION_BACKEND must be lidar or direct")
    deadline = time.monotonic() + settings.vln_max_seconds if settings.vln_max_seconds > 0 else math.inf
    owns_session = session is None
    if session is None:
        session = _new_session()
    if session.closed:
        raise RuntimeError("当前交互会话已经关闭")
    store = session.store
    history_dir = session.history_dir
    global_prompt = (session.manuals.library.base_instructions(backend) if session.manuals is not None else
                     PHONE_MOUNTING_CONTEXT + "\n\n" + MOUNTING_CONTEXT + "\n\n" + instructions_for_backend(backend))
    request_content = {"prompt": prompt, "max_cycles": settings.vln_max_cycles,
                       "max_seconds": settings.vln_max_seconds}
    if images:
        request_content["image_paths"] = images
    request_id = store.add_record("user_request", request_content, cycle=session.cycles + 1, source="user")
    previous_prompt = session.previous_prompt
    recent_results = list(session.recent_results)
    attempted_step = False
    latest_context = None
    operator_interrupted = False
    initialized_references = []
    lidar = LidarClient(store.task_id + "_" + uuid.uuid4().hex) if backend == "lidar" else None
    movements = 0
    print(f"[vln] 当前任务原文记忆：{store.directory}", file=sys.stderr, flush=True)
    try:
        if images:
            try:
                if isinstance(images, (str, bytes)):
                    raise ValueError("images 必须是图片路径列表")
                references = import_references(store, images, request_id, offset=len(session.references))
                session.references.extend(references)
                print(f"[vln] 任务资料初始化：预理解 {len(references)} 张参考图，不占决策轮获取批次。",
                      file=sys.stderr, flush=True)
                initialization_failures = 0
                while True:
                    try:
                        await understand_references(store, references, prompt, settings.model, _model_settings(settings), deadline)
                        break
                    except Exception as exc:
                        if lidar is None or not transient_api_error(exc) or time.monotonic() >= deadline:
                            raise
                        initialization_failures += 1
                        delay = min(15, 2 ** min(initialization_failures - 1, 4))
                        store.add_record("api_reconnect", {"phase": "reference_initialization", "error_type": type(exc).__name__,
                                         "retry_delay_s": delay}, cycle=0, source="model")
                        print(f"[vln] 参考图片预理解临时失败，{delay} 秒后重连；任务尚未发送目标。", file=sys.stderr, flush=True)
                        await asyncio.sleep(min(delay, max(0, deadline - time.monotonic())))
                initialized_references = references
            except asyncio.CancelledError:
                store.add_record("request_end", {"status": "cancelled", "phase": "reference_initialization"},
                                 cycle=session.cycles + 1, source="user_reference", refs=[request_id])
                raise
            except Exception as exc:
                message = "任务未开始：参考图片初始化失败：" + str(exc)
                store.add_record("request_end", {"status": "failed", "phase": "reference_initialization",
                                  "error": type(exc).__name__ + ": " + str(exc)},
                                 cycle=session.cycles + 1, source="user_reference", refs=[request_id])
                return message
        async with AsyncExitStack() as stack:
            sensor_server = await stack.enter_async_context(_sensor_server(120, {"VLN_PHONE_HISTORY_DIR": str(history_dir)}))
            step_server = await stack.enter_async_context(_step_server())
            memory_server = await stack.enter_async_context(_memory_server(store))
            servers = [sensor_server, step_server, memory_server]

            def instructions(context, agent):
                return global_prompt + "\n\n" + context.context.budget_text()

            nav_model_settings = _model_settings(settings, navigation=True)

            navigator = Agent(
                name="VLN Navigator", instructions=instructions, model=settings.model,
                model_settings=nav_model_settings, mcp_servers=servers,
                mcp_config={"convert_schemas_to_strict": False},
                tool_use_behavior=terminal_output, reset_tool_choice=False,
            )
            rounds = range(settings.vln_max_cycles) if settings.vln_max_cycles > 0 else itertools.count()
            for _ in rounds:
                cycle = session.cycles + 1
                if time.monotonic() >= deadline:
                    message = f"导航结束：超过总时长上限（共 {movements} 段）"
                    store.add_record("task_end", message, cycle=cycle, source="navigation")
                    return message
                status_args = {}
                if lidar is not None:
                    status = await lidar.state()
                    reported_pause = None
                    while (status.get("manual_latched") or status.get("operator_paused")) and time.monotonic() < deadline:
                        pause_kind = "operator" if status.get("operator_paused") else "handheld"
                        if reported_pause != pause_kind:
                            message = ("自动导航已显式暂停；地图继续更新，等待用户明确恢复。" if pause_kind == "operator" else
                                       "检测到手柄输入，自动目标已撤销；手柄回中后自动继续并重新规划。")
                            print("[vln] " + message, file=sys.stderr, flush=True)
                            reported_pause = pause_kind
                        await asyncio.sleep(min(.1, max(0, deadline - time.monotonic())))
                        status = await lidar.state()
                    if reported_pause is not None and not (status.get("manual_latched") or status.get("operator_paused")):
                        print("[vln] 控制已释放；从当前位置重新规划。", file=sys.stderr, flush=True)
                    status_args = {"motion_backend": "lidar", "navigation_state": status}
                    store.add_record("navigation_status", status, cycle=cycle, source="lidar")
                context, inputs = initial_context(prompt, cycle, store, previous_prompt, recent_results,
                                                  references=session.references, **status_args)
                context.lidar_client = lidar
                context.manuals = session.manuals
                context.user_request_id = request_id
                if initialized_references:
                    seed_reference_annotations(context, initialized_references)
                    initialized_references = []
                latest_context = context
                session.cycles = cycle
                context.prompt_record_ids.insert(0, request_id)
                context.deadline = deadline
                context.history_dir = history_dir
                for server in servers:
                    server.bind(context)
                print(f"[vln] 第 {cycle} 轮：自主选择回答、信息或运动，预算 0/{context.batch_limit} 批。", file=sys.stderr, flush=True)
                try:
                    while context.terminal_result is None:
                        remaining_turns = context.model_limit - context.model_requests + context.transient_failures
                        if remaining_turns <= 0:
                            raise RuntimeError("本轮模型请求达到上限，获取预算未刷新")
                        try:
                            result = await asyncio.wait_for(
                                Runner.run(navigator, inputs, context=context, hooks=NavigationHooks(),
                                           max_turns=remaining_turns,
                                           run_config=RunConfig(call_model_input_filter=filter_model_input)),
                                timeout=None if math.isinf(deadline) else max(.001, deadline - time.monotonic()),
                            )
                        except ManualControlPause:
                            # The final bridge already owns the latch. Observing
                            # status here cannot release it or resurrect a goal.
                            context.finish("interrupted", {}, {"ok": False, "error": "manual_override"})
                            break
                        except Exception as exc:
                            if lidar is None or not transient_api_error(exc) or time.monotonic() >= deadline:
                                raise
                            mark_image_request_failed(context, type(exc).__name__)
                            context.transient_failures += 1
                            delay = min(15, 2 ** min(context.transient_failures - 1, 4))
                            store.add_record("api_reconnect", {"error": type(exc).__name__ + ": " + str(exc),
                                "retry_delay_s": delay, "model_request": context.model_requests,
                                "batches_used": context.batches_used}, cycle=cycle, source="model")
                            print(f"[vln] API 临时失败，{delay} 秒后重连；已接受目标继续执行，获取预算不刷新。", file=sys.stderr, flush=True)
                            if context.retry_input is not None:
                                inputs = context.retry_input
                            # The input filter replaced inline manuals with
                            # references. Re-deliver this exact failed request's
                            # fresh snapshots even if the LRU has since evicted one.
                            context.pending_tool_manuals.update(getattr(context, "_last_tool_manual_pending", {}))
                            # A failed request has no annotation/reuse decision.
                            # Retry its exact visible assets, preserving time.
                            requests = getattr(context, "image_requests", [])
                            if requests:
                                context.image_next_reuse_ids = [entry["image_id"] for entry in requests[-1]["images"]]
                            await asyncio.sleep(min(delay, max(0, deadline - time.monotonic())))
                            continue
                        if context.terminal_result is None:
                            # A provider returning plain text must not create a
                            # fresh cycle or replenish the information budget.
                            inputs = result.to_input_list() + [{"role": "user", "content":
                                "本轮尚未回答、提交运动或结束。请选必要的信息工具、answer_user、" + ("set_lidar_goal" if lidar else "step") + "或finish_navigation。" + context.budget_text()}]
                except asyncio.CancelledError:
                    mark_image_request_failed(context, "CancelledError")
                    if context.terminal_result is None:
                        context.finish("error", {}, {"ok": False, "error": "navigation_cancelled"})
                    raise
                except Exception as exc:
                    mark_image_request_failed(context, type(exc).__name__)
                    if context.terminal_result is None:
                        context.finish("error", {}, {"ok": False, "error": type(exc).__name__ + ": " + str(exc)})
                    print(f"[vln] 本轮异常已保留原文与工具进度：{exc}", file=sys.stderr, flush=True)
                terminal = context.terminal_result
                print(context.final_text, flush=True)
                if terminal is None:
                    return "导航结束：本轮没有可确认的结果"
                session.remember(context)
                attempted_step = attempted_step or context.step_dispatched
                if terminal["kind"] == "answer":
                    store.add_record("request_end", terminal, cycle=cycle, source="conversation")
                    return terminal["receipt"]["answer"]
                if terminal["kind"] == "finish":
                    receipt = terminal["receipt"]
                    success = receipt.get("status") == "arrived"
                    store.add_record("task_end", terminal, cycle=cycle, source="navigation")
                    return f"{'导航成功' if success else '导航结束'}：{terminal['reason']}（共 {movements} 段）"
                if terminal["kind"] == "interrupted":
                    # Input release automatically starts a fresh decision;
                    # never restore a pre-takeover goal or old model decision.
                    await asyncio.sleep(.2)
                    previous_prompt = session.previous_prompt
                    recent_results = list(session.recent_results)
                    continue
                if terminal["kind"] == "goal":
                    movements += 1
                    previous_prompt = session.previous_prompt
                    recent_results = list(session.recent_results)
                    continue
                if terminal["kind"] != "step":
                    store.add_record("task_end", terminal, cycle=cycle, source="navigation")
                    return f"导航结束：{terminal['reason']}（共 {movements} 段）"
                receipt = terminal["receipt"]
                if any(receipt.get(axis, 0) != 0 for axis in ("lx", "ly", "rx")):
                    movements += 1
                previous_prompt = session.previous_prompt
                recent_results = list(session.recent_results)
                wait = min(remaining_wait(receipt), max(0, deadline - time.monotonic()))
                if wait > 0:
                    await asyncio.sleep(wait)
            message = f"导航结束：达到总轮数上限 {settings.vln_max_cycles}（共 {movements} 段）"
            store.add_record("task_end", message, cycle=session.cycles, source="navigation")
            return message
    except asyncio.CancelledError:
        # A provider may itself raise CancelledError. Only cancellation of the
        # caller's task (including asyncio.run's Ctrl+C) is an operator stop.
        operator_interrupted = bool(asyncio.current_task().cancelling())
        raise
    except KeyboardInterrupt:
        operator_interrupted = True
        raise
    finally:
        if lidar is not None:
            if operator_interrupted:
                receipt = await asyncio.shield(lidar.cancel("operator_interrupt"))
                store.add_record("navigation_cancel", receipt, cycle=session.cycles, source="lidar")
                if lidar.dispatched and not receipt.get("ok"):
                    print("[vln] 取消目标尚未确认，请检查雷达状态或使用手柄接管。", file=sys.stderr, flush=True)
            else:
                try:
                    receipt = await asyncio.shield(lidar.handoff())
                except asyncio.CancelledError:
                    # Ctrl+C can arrive while the normal finalizer fences an
                    # unresolved submit. It remains an explicit operator stop.
                    if asyncio.current_task().cancelling():
                        receipt = await asyncio.shield(lidar.cancel("operator_interrupt"))
                        store.add_record("navigation_cancel", receipt, cycle=session.cycles, source="lidar")
                    if owns_session:
                        session.close()
                    raise
                store.add_record("navigation_handoff", receipt, cycle=session.cycles, source="lidar")
                if receipt.get("last_accepted_goal_id"):
                    print("[vln] Astra 本次规划已结束，执行权保留在雷达；是否仍在运动请以雷达目标状态为准。", file=sys.stderr, flush=True)
                if not receipt.get("ok"):
                    print("[vln] 回执未决的目标撤销尚未确认，请检查雷达状态或使用手柄接管。", file=sys.stderr, flush=True)
        if lidar is None and (attempted_step or (latest_context is not None and latest_context.step_dispatched)):
            release_stick()
        if owns_session:
            session.close()


# Compatibility names call the same execution path; neither classifies keywords.
navigate = run_task
chat = run_task


async def interactive():
    _require_api_key()
    session = None
    try:
        while True:
            try:
                prompt = input("vln> ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if prompt.lower() in {"exit", "quit", ":q"}:
                break
            if not prompt:
                continue
            try:
                parsed = parse_interactive_input(prompt)
            except ValueError as exc:
                print("任务输入错误：" + str(exc), file=sys.stderr, flush=True)
                continue
            if session is None:
                session = _new_session()
            image_args = {"images": parsed.images} if parsed.images else {}
            print(await run_task(parsed.prompt, session=session, **image_args))
    finally:
        if session is not None:
            session.close()


def main():
    ensure_shared_directories()
    try:
        if len(sys.argv) > 1:
            try:
                parsed = parse_task_input(sys.argv[1:])
            except ValueError as exc:
                print("任务输入错误：" + str(exc), file=sys.stderr, flush=True)
                raise SystemExit(2)
            image_args = {"images": parsed.images} if parsed.images else {}
            print(asyncio.run(chat(parsed.prompt, **image_args)))
        else:
            asyncio.run(interactive())
    except KeyboardInterrupt:
        print("\n[vln] 用户中断，任务已退出。", file=sys.stderr, flush=True)
        raise SystemExit(130) from None

if __name__ == "__main__":
    main()
