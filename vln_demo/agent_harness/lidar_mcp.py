"""Map-goal catalogue for the compatibility task runtime."""
import asyncio
from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import ListToolsResult, Tool
from .step_server import list_tools as common_tools, call_tool as common_call, _result


async def list_tools(ctx, params):
    existing = await common_tools(ctx, params)
    tools = [tool for tool in existing.tools if tool.name != "step"]
    tools.insert(0, Tool(name="set_lidar_goal", description=(
        "Replace the single goal and clear the queue using absolute map x/y in metres. Optional yaw_deg is "
        "counter-clockwise from map +X; omit it for no terminal alignment. Coordinates must have a reliable "
        "map-frame basis; never send camera pixels or geographic coordinates directly. "
        "For both final goals and necessary intermediate points, first locate them relative to the robot "
        "from available evidence, rotate body-relative forward/left offsets into the map frame using the "
        "current lidar pose.yaw (radians), then add pose.x/y and submit the absolute coordinates directly "
        "without a radar image; never add body-frame offsets to map coordinates without this rotation. "
        "Combine Pocket 3 images, phone images, computed navigation routes and references; prefer "
        "justified long-distance goals and necessary intermediate constraints. Phone images have limited view; "
        "routes depend on localization and freshness. Pocket 3 is mounted approximately 1.55 metres above "
        "ground and has an independently rotatable gimbal; its device angles are not robot heading. "
        "Lidar handles low-level path planning, avoidance and tracking; do not audit its path "
        "or turn ordinary obstacles into short probing goals. Respect avoidance, emergency stops, explicit pauses and handheld control. "
        "Change the goal only for a justified next stage, changed route constraints or an impassable route. "
        "This compatibility tool has no ordered intermediate-point editing; use available Codex queue tools for that. "
        "Call alone, never with information tools. Acceptance ends this round, not the task: continue observing "
        "and deciding while moving. Do not resend unchanged goals, poll rapidly, exit or merely wait for arrival. "
        "Acceptance is not arrival; actual planning and execution determine feasibility. For ordinary questions use answer_user."),
        inputSchema={"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"},
            "yaw_deg": {"type": "number"}, "reason": {"type": "string"}},
            "required": ["x", "y", "reason"], "additionalProperties": False}))
    for tool in tools:
        tool.description = tool.description.replace("step", "set_lidar_goal")
        if tool.name == "finish_navigation":
            tool.description = "End planning only after verified task completion, user stop, handheld takeover, emergency stop or explicit pause. Missing information, tool errors or goal acceptance alone do not end the task. This tool does not cancel accepted lidar goals or stop the robot. Call alone."
        elif tool.name == "answer_user":
            tool.description = "Answer an independent ordinary question without movement. Do not use this terminating tool for interim navigation updates; continue the task loop. It does not cancel accepted lidar goals or stop the robot. Call alone."
    return ListToolsResult(tools=tools)


async def call_tool(ctx, params):
    if params.name == "set_lidar_goal":
        # The compatibility task runtime intercepts and dispatches this action
        # through its receipt client. This catalogue has no standalone transport.
        return _result({"ok": False, "accepted": False, "error": "trusted_execution_context_required"}, error=True)
    return await common_call(ctx, params)


server = Server("vln-lidar-goals", on_list_tools=list_tools, on_call_tool=call_tool)


async def main():
    async with stdio_server() as (read_stream, write_stream):
        await server.run(read_stream, write_stream, server.create_initialization_options())


if __name__ == "__main__":
    asyncio.run(main())
