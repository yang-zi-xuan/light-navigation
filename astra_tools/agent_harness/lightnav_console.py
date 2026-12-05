"""Operator terminal for direct LightNav navigation through the existing bridge."""

import argparse
import asyncio
import json
import os
import signal
import stat
import sys
import uuid

from .codex_runtime import RobotRuntime
from .codex_tools import NAVIGATION_IMAGE_SOURCES


HELP = (
    "输入导航指令后回车。/status 查看状态，/query [请求ID] 查询回执，"
    "/watch [请求ID] 跟踪进度，/stop 停止本会话，/exit 退出。"
)
WATCH_END_STATES = {"completed", "prediction_failed", "stopped", "stop_unconfirmed", "superseded"}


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


async def watch_request(runtime, request_id, output, shutdown):
    output("跟踪回执期间可按 Ctrl+C 停止本会话并退出。")
    previous = None
    while not shutdown.is_set():
        receipt, _ = await runtime.call("navigation_query", {"request_id": request_id})
        state = receipt.get("state")
        change = (state, receipt.get("sequence"), receipt.get("reason"), receipt.get("error"))
        if change != previous:
            show(output, "导航回执", receipt)
            previous = change
        if not receipt.get("ok") or state in WATCH_END_STATES:
            return
        try:
            await asyncio.wait_for(shutdown.wait(), timeout=0.5)
        except asyncio.TimeoutError:
            continue


async def submit(runtime, instruction, output, shutdown, camera_source):
    input_id = uuid.uuid4().hex
    runtime.emit("lightnav.console.input", input_id=input_id, instruction=instruction, camera_source=camera_source)
    result = {"outcome": "interrupted"}
    try:
        observed, _ = await runtime.call("navigation_observe", {"sources": [camera_source]}, input_id=input_id)
        if shutdown.is_set():
            return None
        observation = next(iter(observed.get("observations", ())), {})
        token = observation.get("observation_token")
        if not observed.get("ok") or not token:
            cause = (observation.get("navigation_observation_error") or observation.get("error")
                     or observed.get("error") or "camera_observation_unavailable")
            result.update(outcome="no_frame", reason=cause)
            output(f"相机 {camera_source} 当前没有可提交的画面（{cause}）。")
            return None
        receipt, _ = await runtime.call("navigation_submit", {"instruction": instruction, "observation_tokens": [token]},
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
        runtime.emit("lightnav.console.result", input_id=input_id, **result)


async def run_console(runtime, read_line, output, shutdown, camera_source="phone"):
    output(f"LightNav 0.5 直接导航 · 相机 {camera_source}")
    output(HELP)
    latest_request = None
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
                accepted = await submit(runtime, instruction, output, shutdown, camera_source)
                latest_request = accepted or latest_request
                continue

            command, _, value = instruction.partition(" ")
            value = value.strip()
            if command == "/exit" and not value:
                break
            if command == "/status" and not value:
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
                    await watch_request(runtime, request_id, output, shutdown)
                else:
                    receipt, _ = await runtime.call("navigation_query", {"request_id": request_id})
                    show(output, "导航回执", receipt)
            else:
                output(HELP)
    finally:
        try:
            if runtime.dispatched:
                receipt, _ = await runtime.call("navigation_stop", {"reason": "lightnav_console_closed"})
                show(output, "退出时的停止回执", receipt)
                stopped = bool(receipt.get("ok"))
        finally:
            await runtime.close(cancel=False)
    return 0 if stopped else 1


async def stdio_console(camera_source):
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

            session = PromptSession()

            async def read_line():
                try:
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
                                         lambda line: print(line, flush=True), shutdown, camera_source)
        return await run_console(RobotRuntime(**runtime_options), read_line,
                                 lambda line: print(line, flush=True), shutdown, camera_source)
    finally:
        if transport is not None:
            transport.close()
        for signum in signals:
            loop.remove_signal_handler(signum)


def main():
    parser = argparse.ArgumentParser(description="LightNav 0.5 直接导航")
    parser.add_argument("--source", choices=NAVIGATION_IMAGE_SOURCES, default="phone",
                        help="用于 LightNav 推理的 RGB 相机来源")
    args = parser.parse_args()
    sys.exit(asyncio.run(stdio_console(args.source)))


if __name__ == "__main__":
    main()
