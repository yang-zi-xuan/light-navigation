from __future__ import annotations
import asyncio
import json
from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import CallToolResult, ListToolsResult, TextContent, Tool
from .vln_stick import STEP_DURATION_MIN_S, STEP_DURATION_MAX_S, bridge_request


def _result(payload: dict, error: bool = False) -> CallToolResult:
    return CallToolResult(
        content=[TextContent(type="text", text=json.dumps(payload, separators=(",", ":"), ensure_ascii=False))],
        isError=error,
    )


async def list_tools(ctx, params) -> ListToolsResult:
    return ListToolsResult(tools=[
        Tool(
            name="step",
            description=(
                "Hold one substitute joystick command for a short segment. "
                "lx, ly, and rx use the Unitree wireless-controller axes: positive ly moves forward, "
                "positive lx strafes right, positive rx turns right. "
                "The controller deadband is 0.15 on each axis: absolute values at or below 0.15 produce zero motion, "
                "and 0.16 to 0.22 barely moves the robot. "
                "Axes are in [-1, 1]. When the active policy is unknown, use the common configuration's full-forward nominal speed of about 0.5 m/s as an initial estimate, not measured velocity. Outside the 0.15 deadband the axis magnitude is rescaled by (abs(axis)-0.15)/0.85. A known D435 policy instead limits planar speed to 0.8 m/s and yaw to 0.8 rad/s. "
                "Estimate distance to the next point from available views and context and use duration_s = distance / estimated_speed. Refine the estimate using the stick amplitude, known policy and later observations. For smaller turns use an effective amplitude above the deadband; rx is not an angle and a policy speed limit is not calibrated angular velocity. "
                "Choose duration_s between 1.0 and 60.0 seconds based on the required displacement and turn angle. When available information is sufficient, prefer longer continuous segments and decisive progress rather than habitual 1 or 2 second steps; 8 meters at an estimated 0.5 m/s may use about 16 seconds. 60.0 seconds is the maximum, not a fixed duration. "
                "Choose information sources autonomously and request only necessary information. Use step when the user requests actual chassis movement or an explicit stationary wait; explanations, capability questions and route advice should use answer_user without a chassis command. If movement intent is ambiguous, use answer_user to clarify. For an actual movement request you may call step directly from existing context. An accepted step immediately ends this cycle without a further model reply; only after its actual deadline does the next cycle start. Select one step alone, never in a batch with observations or another terminal tool. Exact zero axes are permitted for a deliberate stationary wait, but are not required when a target is unseen. "
                "An exactly zero step does not require fresh phone/color or Livox data, but real-remote override, buttons, e-stop, finite command validation and duration limits still apply. Any nonzero axis retains normal sensor freshness requirements, even below the controller deadband. "
                "For a task to ascend or cross steps or a platform, plan the approach, alignment, and forward motion; the lower-level controller executes gait, balance, and foot placement. "
                "reason is a brief public decision explanation: intended action, estimated distance and nominal speed basis when relevant, and why the duration fits the task. No separate long explanation or post-step final reply is required. "
                "This publishes lx, ly, rx, and duration_s on /vln/command. "
                "A gate thread reads that topic and repeats only lx, ly, rx on /vln/stick at 50 Hz until the duration elapses, then publishes zeros. "
                "/wirelesscontroller is not modified. The real remote, e-stop, and buttons preempt this command."
            ),
            inputSchema={
                "type": "object",
                "properties": {
                    "lx": {"type": "number"},
                    "ly": {"type": "number"},
                    "rx": {"type": "number"},
                    "duration_s": {"type": "number", "minimum": STEP_DURATION_MIN_S, "maximum": STEP_DURATION_MAX_S},
                    "reason": {"type": "string"},
                },
                "required": ["lx", "ly", "rx", "duration_s", "reason"],
                "additionalProperties": False,
            },
        ),
        Tool(
            name="finish_navigation",
            description=(
                "End the current navigation task using available information. "
                "Use status=arrived when the user's requested final position or state is satisfied; "
                "one confirmation is sufficient. Use status=stopped for a user stop or control takeover/stop. "
                "Missing information or tool errors alone do not end the task; continue using existing information. "
                "This tool does not publish a chassis command or read sensors. "
                "Call it alone, not together with step or information tools."
            ),
            inputSchema={
                "type": "object",
                "properties": {
                    "status": {"type": "string", "enum": ["arrived", "stopped"]},
                    "reason": {"type": "string"},
                },
                "required": ["status", "reason"],
                "additionalProperties": False,
            },
        ),
        Tool(
            name="answer_user",
            description=(
                "Return the complete answer or clarification question to the user and immediately end this cycle. "
                "Use for ordinary questions, explanations, capability discussions and route advice, with optional "
                "observations only when necessary. Do not turn an informational request into chassis movement. "
                "If it is unclear whether the user wants actual movement or just advice, ask for clarification here. "
                "This tool does not contact the execution bridge, publish commands or read sensors. "
                "Call it alone, not together with step, finish_navigation or information tools; "
                "no further model reply is needed after answered=true."
            ),
            inputSchema={
                "type": "object",
                "properties": {"answer": {"type": "string", "minLength": 1}},
                "required": ["answer"],
                "additionalProperties": False,
            },
        ),
    ])


async def call_tool(ctx, params) -> CallToolResult:
    if params.name == "answer_user":
        arguments = params.arguments
        if (not isinstance(arguments, dict) or set(arguments) != {"answer"}
                or not isinstance(arguments.get("answer"), str) or not arguments["answer"].strip()):
            return _result({"ok": False, "answered": False, "error": "invalid_answer_arguments"}, error=True)
        return _result({"ok": True, "answered": True, "answer": arguments["answer"]})
    if params.name == "finish_navigation":
        arguments = params.arguments
        if (not isinstance(arguments, dict) or set(arguments) != {"status", "reason"}
                or arguments.get("status") not in ("arrived", "stopped")
                or not isinstance(arguments.get("reason"), str) or not arguments["reason"].strip()):
            return _result({"ok": False, "finished": False, "error": "invalid_finish_arguments"}, error=True)
        return _result({"ok": True, "finished": True,
                        "status": arguments["status"], "reason": arguments["reason"]})
    if params.name != "step":
        return _result({"ok": False, "accepted": False, "error": "unknown tool"}, error=True)
    arguments = params.arguments or {}
    response = bridge_request({
        "op": "step",
        "lx": arguments.get("lx"),
        "ly": arguments.get("ly"),
        "rx": arguments.get("rx"),
        "duration_s": arguments.get("duration_s"),
    })
    return _result(response, error=not bool(response.get("ok")))


server = Server("vln-step", on_list_tools=list_tools, on_call_tool=call_tool)


async def main():
    async with stdio_server() as (read_stream, write_stream):
        await server.run(read_stream, write_stream, server.create_initialization_options())


if __name__ == "__main__":
    asyncio.run(main())
