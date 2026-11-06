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
        "Submit a task-level map-frame destination in metres. Combine detailed visual information, "
        "wide-field and long-range lidar information, phone navigation and reference routes to plan goals "
        "and necessary intermediate points. Prefer justified long-distance plans. Phone images provide "
        "rich detail but a limited view; phone routes depend on localization precision and freshness. "
        "Lidar covers wider and farther areas, but environmental or hardware conditions may introduce "
        "substantial nearby noise, distortion, missed or false detections. Bright cells or absent obstacles "
        "do not prove traversability. Respect low-level obstacle avoidance, emergency stops and stop constraints. "
        "Goals may be outside the displayed map: use justified absolute map x/y, never out-of-image pixels "
        "or geographic coordinates directly. Image bounds are not goal bounds; planning and execution "
        "remain subject to the actual low-level receipt. "
        "Lidar handles low-level path planning, obstacle avoidance and tracking; do not recompute or audit its path. "
        "Do not turn ordinary obstacles into short probing goals or detailed walking instructions. "
        "Update the destination when reliable information supports a next-stage goal, task/semantic constraints "
        "change, or feedback shows the route is impassable. This compatibility tool only replaces a single goal; "
        "ordered intermediate-point editing requires the Codex queue tools. Optional yaw_deg is a terminal "
        "heading, counter-clockwise about map +Z; omit it to follow the path without terminal alignment. "
        "Acceptance ends only this decision round: keep the high-level task loop running while the robot executes. "
        "Actively read relevant current status, images, road/environment semantics and execution feedback; "
        "do not exit or merely wait for arrival after handing off a goal. Do not resend unchanged goals or poll rapidly. "
        "The newest goal replaces the previous goal. Acceptance is not arrival. Call alone, never with information tools. "
        "Use only for requested physical navigation; use answer_user for questions. Handheld control always preempts."),
        inputSchema={"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"},
            "yaw_deg": {"type": "number"}, "reason": {"type": "string"}},
            "required": ["x", "y", "reason"], "additionalProperties": False}))
    for tool in tools:
        tool.description = tool.description.replace("step", "set_lidar_goal")
        if tool.name == "finish_navigation":
            tool.description = "End Astra planning only after verified task completion, a user stop request, or a concrete blocker that prevents continuation. Do not finish merely because a goal was accepted or while normal navigation continues. Accepted goals remain under lidar execution: this is exit behavior, not a handoff-and-exit strategy, and this tool does not stop the robot. Call alone."
        elif tool.name == "answer_user":
            tool.description = "Answer or clarify an independent ordinary question without requesting movement. Do not use this terminating tool for an interim navigation update before task completion is verified; keep the high-level observation/decision loop running. Accepted goals remain under lidar execution if this tool exits, and it does not stop the robot. Call alone."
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
