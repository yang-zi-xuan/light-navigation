"""Operator terminal for direct LightNav navigation through the existing bridge."""

import argparse
import asyncio
import json
import os
import signal
import stat
import sys
import uuid

from . import amap_switch
from .codex_runtime import RobotRuntime
from .navigation_notices import END_MESSAGES, TaskNotices


HELP = (
    "输入导航指令后回车。/source [phone|insta360] 查看或选择下一条任务的相机，"
    "/amap [on|off|status] 控制手机高德文字接入，/status 查看状态，/query [请求ID] 查询回执，"
    "/watch [请求ID] 跟踪进度，/stop 停止本会话，/exit 退出。任务结束时自动提示。"
)
CAMERAS = {"phone": "胸前手机", "insta360": "Insta360 全景"}


def show(output, label, receipt):
    output(f"{label} {json.dumps(receipt, ensure_ascii=False, separators=(',', ':'))}")


async def next_line(read_line, shutdown):
    line = asyncio.create_task(read_line())
    ending = asyncio.create_task(shutdown.wait())
    try:
        await asyncio.wait((line, ending), return_when=asyncio.FIRST_COMPLETED)
        return "" if shutdown.is_set() else line.result()
    finally:
        line.cancel()
        ending.cancel()
        await asyncio.gather(line, ending, return_exceptions=True)


async def watch_request(runtime, request_id, output, shutdown, notices):
    output("跟踪回执期间可按 Ctrl+C 停止本会话并退出。")
    previous = None
    while not shutdown.is_set():
        receipt, _ = await runtime.call("navigation_query", {"request_id": request_id})
        state = receipt.get("state")
        change = (state, receipt.get("sequence"), receipt.get("reason"), receipt.get("error"))
        if change != previous:
            show(output, "导航回执", receipt)
            previous = change
        notices.observe(request_id, receipt)
        if not receipt.get("ok") or state in END_MESSAGES:
            return
        try:
            await asyncio.wait_for(shutdown.wait(), timeout=0.5)
        except asyncio.TimeoutError:
            continue


async def submit(runtime, instruction, source, output):
    input_id = uuid.uuid4().hex
    runtime.emit("lightnav.console.input", input_id=input_id, instruction=instruction, camera_source=source)
    result = {"outcome": "interrupted"}
    try:
        receipt, _ = await runtime.call("navigation_submit", {"instruction": instruction, "source": source},
                                        input_id=input_id)
        if receipt.get("accepted"):
            request_id = receipt.get("request_id")
            result.update(outcome="accepted", request_id=request_id)
            show(output, "LightNav 已受理", receipt)
            return request_id
        unconfirmed = receipt.get("command_outcome_unknown")
        result.update(outcome="unconfirmed" if unconfirmed else "failed",
                      reason=receipt.get("reason") or receipt.get("error"))
        show(output, "提交结果未确认" if unconfirmed else "提交失败", receipt)
        return None
    finally:
        runtime.emit("lightnav.console.result", input_id=input_id, camera_source=source, **result)


async def run_console(runtime, read_line, output, shutdown, source="phone"):
    output(f"LightNav 0.5 连续导航 · {CAMERAS[source]} ({source})")
    output(HELP)
    latest_request = None
    notices = TaskNotices(runtime, output)
    stopped = True
    try:
        while not shutdown.is_set():
            line = await next_line(read_line, shutdown)
            if not line:
                break
            instruction = line.strip()
            if not instruction:
                continue
            if not instruction.startswith("/"):
                accepted = await submit(runtime, instruction, source, output)
                if accepted:
                    latest_request = accepted
                    notices.track(accepted, instruction)
                continue

            command, _, value = instruction.partition(" ")
            value = value.strip()
            if command == "/exit" and not value:
                break
            if command == "/source":
                if value and value not in CAMERAS:
                    output("可选相机为 phone（胸前手机）或 insta360（全景）。")
                    continue
                source = value or source
                output(f"下一条任务的相机 · {CAMERAS[source]} ({source})")
            elif command == "/amap":
                try:
                    setting = amap_switch.configure(value or "status")
                    output("高德导航文字接入 · " + ("已开启" if setting["amap_guidance_enabled"] else "已关闭"))
                except (ValueError, OSError) as exc:
                    output(f"高德开关操作失败 · {exc}")
            elif command == "/status" and not value:
                receipt, _ = await runtime.call("navigation_status", {})
                show(output, "导航状态", receipt)
            elif command == "/stop" and not value:
                receipt, _ = await runtime.call("navigation_stop", {"reason": "lightnav_console_stop"})
                show(output, "停止回执", receipt)
            elif command in {"/query", "/watch"}:
                request_id = value or latest_request
                if not request_id:
                    output("当前会话还没有导航请求。")
                elif command == "/watch":
                    await watch_request(runtime, request_id, output, shutdown, notices)
                else:
                    receipt, _ = await runtime.call("navigation_query", {"request_id": request_id})
                    show(output, "导航回执", receipt)
                    notices.observe(request_id, receipt)
            else:
                output(HELP)
    finally:
        try:
            await notices.close()
            if runtime.dispatched:
                receipt, _ = await runtime.call("navigation_stop", {"reason": "lightnav_console_closed"})
                show(output, "退出时的停止回执", receipt)
                stopped = bool(receipt.get("ok"))
        finally:
            await runtime.close(cancel=False)
    return 0 if stopped else 1


async def stdio_console(source="phone"):
    loop = asyncio.get_running_loop()
    shutdown = asyncio.Event()
    signals = (signal.SIGINT, signal.SIGTERM)
    for signum in signals:
        loop.add_signal_handler(signum, shutdown.set)

    transport = None
    runtime_options = {"source": "lightnav_console", "archive_observations": False}
    try:
        stdin = sys.stdin
        fd = stdin.fileno()
        mode = os.fstat(fd).st_mode
        if stdin.isatty() and sys.stdout.isatty():
            from prompt_toolkit import PromptSession
            from prompt_toolkit.patch_stdout import patch_stdout

            session = PromptSession()

            async def read_line():
                try:
                    with patch_stdout():
                        return await session.prompt_async("lightnav> ", handle_sigint=False) + "\n"
                except EOFError:
                    return ""
                except KeyboardInterrupt:
                    shutdown.set()
                    return ""
        elif stat.S_ISREG(mode) or (stat.S_ISCHR(mode) and not stdin.isatty()):
            async def read_line():
                return stdin.readline()
        else:
            reader = asyncio.StreamReader()
            with os.fdopen(os.dup(fd), "rb", buffering=0) as stream:
                transport, _ = await loop.connect_read_pipe(lambda: asyncio.StreamReaderProtocol(reader), stream)

                async def read_line():
                    return (await reader.readline()).decode(stdin.encoding or "utf-8", errors="replace")

                return await run_console(RobotRuntime(**runtime_options), read_line,
                                         lambda line: print(line, flush=True), shutdown, source)
        return await run_console(RobotRuntime(**runtime_options), read_line,
                                 lambda line: print(line, flush=True), shutdown, source)
    finally:
        if transport is not None:
            transport.close()
        for signum in signals:
            loop.remove_signal_handler(signum)


def main():
    parser = argparse.ArgumentParser(description="LightNav 0.5 直接导航")
    parser.add_argument("--source", choices=CAMERAS, default="phone")
    args = parser.parse_args()
    sys.exit(asyncio.run(stdio_console(args.source)))


if __name__ == "__main__":
    main()
