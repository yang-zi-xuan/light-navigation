"""Operator entry point for an independent turn through the navigation bridge."""

import argparse
import asyncio
import json
import math
import signal

from .codex_runtime import RobotRuntime


async def turn(runtime, degrees, output=print):
    def show(receipt):
        output(json.dumps(receipt, ensure_ascii=False))

    try:
        async with asyncio.timeout(15):
            receipt = await runtime.netnav_turn(degrees)
            show(receipt)
            if not receipt.get("accepted"):
                return 1
            request_id = receipt["request_id"]
            while True:
                receipt = await runtime.query(request_id)
                state = receipt.get("state")
                if (not receipt.get("ok") or
                        state in {"completed", "turn_completed", "stopped", "stop_unconfirmed", "superseded"}):
                    show(receipt)
                    return 0 if state in {"completed", "turn_completed"} else 1
                await asyncio.sleep(0.2)
    except TimeoutError:
        show({"ok": False, "error": "turn_receipt_timeout"})
        return 1
    finally:
        await runtime.close()


async def stdio_turn(degrees):
    loop = asyncio.get_running_loop()
    task = asyncio.current_task()
    loop.add_signal_handler(signal.SIGTERM, task.cancel)
    try:
        return await turn(RobotRuntime(source="netnav_cli"), degrees)
    finally:
        loop.remove_signal_handler(signal.SIGTERM)


def main():
    parser = argparse.ArgumentParser(description="NetNav 独立转身")
    parser.add_argument("--degrees", type=float, required=True, help="转身角度，左正右负")
    args = parser.parse_args()
    if not math.isfinite(args.degrees) or not 0 < abs(args.degrees) <= 180:
        parser.error("角度须在 -180 到 180 度之间且非零")
    try:
        return asyncio.run(stdio_turn(args.degrees))
    except (KeyboardInterrupt, asyncio.CancelledError):
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
