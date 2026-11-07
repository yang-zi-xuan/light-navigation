"""Map-goal catalogue for the compatibility task runtime."""
import asyncio
from .navigation_manual import read_manual
from .legacy_api_contract import tool_description
from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import ListToolsResult, Tool
from .step_server import list_tools as common_tools, call_tool as common_call, _result


async def list_tools(ctx, params):
    existing = await common_tools(ctx, params)
    tools = [tool for tool in existing.tools if tool.name != "step"]
    tools.insert(0, Tool(name="set_lidar_goal", description=(
        tool_description("set_lidar_goal")),
        inputSchema={"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"},
            "yaw_deg": {"type": "number"}, "reason": {"type": "string"}},
            "required": ["x", "y", "reason"], "additionalProperties": False}))
    return ListToolsResult(tools=tools)


async def call_tool(ctx, params):
    if params.name == "set_lidar_goal":
        # The compatibility task runtime intercepts and dispatches this action
        # through its receipt client. This catalogue has no standalone transport.
        return _result({"ok": False, "accepted": False, "error": "trusted_execution_context_required"}, error=True)
    return await common_call(ctx, params)


server = Server("vln-lidar-goals", instructions=read_manual(), on_list_tools=list_tools, on_call_tool=call_tool)


async def main():
    async with stdio_server() as (read_stream, write_stream):
        await server.run(read_stream, write_stream, server.create_initialization_options())


if __name__ == "__main__":
    asyncio.run(main())
