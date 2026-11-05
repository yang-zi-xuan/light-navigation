"""Native stdio MCP for Codex. No API key or Agents SDK is required."""
from __future__ import annotations

import asyncio
import json
import os
import signal
import sys

import anyio
from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import CallToolResult, ImageContent, ListToolsResult, TextContent, Tool, ToolAnnotations

from .codex_runtime import RobotRuntime
from .codex_tools import TOOLS


INSTRUCTIONS = """你控制 Unitree G1，使用当前工具完成用户任务；普通问答不启动运动。

导航四条准则：
1. 用最少的时间和最少的信息做出快速规划，可以移动就立刻下发移动目标。
2. 边移动边决策。移动中只取必要的新位置、画面或路线信息；路线意图不变就保持当前目标，不为观察、思考或普通障碍停走、重发目标。不固定取图顺序、sleep或高频重复轮询，不额外分类、自审、总结或确认。

   移动中规划好后续新点后，直接调用 robot_append_final，把新点追加到当前终点之后；原终点保留为中间点，当前运动继续。

3. 雷达负责路径规划、避障和跟踪。手机路线、相机等额外信息只约束终点、道路和玻璃/草坪等语义限制，通过目标与中间点表达；不复算或验收雷达路径，不安排逐障碍走法。
4. 只按照说明调用工具，不检查错误，不进行错误分析，不分析过程构成，不重复调用工具。模型只负责接收信息和发送运动指令，持续完成任务；用现有信息做出抉择，不因信息缺失或工具错误终止任务。

执行边界：
- 缺失或报错的来源不再反复读取、排查；保持已受理目标，用现有信息选择有依据的后续目标，不等信息齐全。不读源码、日志或进程状态，不修改、启动、重启或修复服务。
- 不重复发送相同指令，不做无变化查询；移动中确需新信息或未知运动回执时只读必要来源、查询原ID，不重发动作。
- 目标受理或经过中间点不算完成。持续推进直到整个任务完成或用户停止；结束显式 robot_stop，按回执报告停止结果。信息缺失或工具报错本身不作为停止理由。
- lidar/direct 不自动切换、不并行输出；手柄、急停、显式暂停优先，不绕过接管。
- Pocket 3 暂时禁用，须用户明确恢复：不调用 robot_camera、observe_pocket3_*、set_pocket3_control，不请求 pocket3、pocket3_hd、camera_state。

工具与坐标：
- 导航模型观测取图必须直接调用原生MCP robot_observe，每次选择1–3个必要来源；普通图够用就不用高清。同次接收TextContent与ImageContent并看图决策，不走exec/CLI路径再view_image，不打印base64或猜路径代替图片输入。客户端未挂载时如实说明并按项目配置连接，不宣称已热挂载。调用示意：robot_observe({"sources":["map_overview","phone"]})。map_overview/map_local 均可选点，不例行取两张。
- 雷达 x/y 是 map 绝对米制坐标，yaw_deg 从 +X 逆时针。可靠 map 坐标可在图外；像素 u/v 必须在对应原图内并使用其 observation_token。手机图和地理坐标不能直接当雷达坐标；转换须有依据。
- 雷达图：底图采用jiarun的/esdf_map黑白灰距离场，/dynamic_obstacles当前障碍为橙色5像素方点，/static_history_obstacles已确认XYZ历史为紫色4像素方点；仅显示最新完整快照，有效空帧清空，不自行累积。颜色表示来源，不表示障碍移动或静止；蓝已走轨迹、黄规划路径、绿起点。map_local默认机器人中心半径参数8米的矩形视口，短边16米、画布最大960像素；map_overview保留全局范围。像素使用对应原图几何和token，不按固定截图尺寸换算。浅色仅表示规划间隙，不表示实测已知空闲；未知与原有健康/新鲜度依据独立局部观测。显示发布时间不当观测时间，按距离场/当前障碍/观测/历史各层年龄判断。local_grid不叠到ESDF上；无ESDF且未收到当前障碍快照时才用黑白观测回退层，收到有效空快照后也不恢复旧占据。来源与可用性看source_grid_topic、display_grid_available、dynamic_available和source_grid_available。规划窗200×200米滚动、局部观测50×50米、0.1米分辨率不变；图幅不等于规划覆盖。
- robot_goal/robot_goal_pixel 替换单目标并清空队列。robot_set_final 必填 clear_intermediates：true清空中间点，false保留未完成点及顺序，当前保留点不中断。按路线约束自主选择。
- robot_append_final 一次原子延长路线：未完成旧终点变为最后中间点，新坐标成为终点，已有顺序与当前执行保留；无旧终点时直接设置，已完成旧终点不重复。转换后最多4个中间点，超限或ID重复整次拒绝；不拆成多次调用。
- robot_add_waypoint 最多4个中间点，before_id可插到指定点前；无终点时暂存不执行。robot_remove_waypoints 仅删中间点，ID/顺序看 waypoint_queue。不要为凑数量加点。
- 目标、队列、直控和手机写入使用唯一 request_id；robot_stop只传reason。结果未知用 robot_query 查原ID，不能换ID重发。米制点和按ID编辑无需token或额外健康/身份预检；身份字段仅关联回执。任务保持同一MCP连接及owner；CLI仅供人工/调试，保持同一 --session且进程退出不会停止导航，不能把它与MCP owner混作同一会话。
- 图片按任务自动异步归档：手机普通/高清图、导航地图/全屏截图（含调整视野后返回的截图）保存到“提取信息”，information_archive返回路径/状态；点指令的雷达原图、标注图和JSON保存到“决策”，radar_archive返回路径/状态。无需为归档额外取图、检查或重试；意图虚线不是规划路径。

手机导航：
- 可按需联网、网页搜索、抓取及调用外部地图接口，结合手机工具获取地图、道路路线和地点坐标。实时定位以实际观测为准；核验坐标来源与坐标系，不编造坐标。
- GPS为WGS84；手机路线/地图为GCJ02，均非map坐标。地理方向不是机身朝向，网络粗定位不是GPS，步行ETA不是运动时长。
- set_phone_navigation_target 使用已核验GCJ02终点及最多8个途经点；start_navigation=true请求步行导航，默认false仅设目标，不移动机器人。
- 回读route，核对target_request_id、destination、target_waypoints以及ok/fresh/navigable。accepted/confirmed不表示已有定位或路线；waiting_location表示等待定位。未知结果读手机状态，robot_query不查手机请求。
- route为文字指引，route_map为地图，route_screen为完整导航界面。图片ok/fresh与导航navigation_ok/navigable分别判断；地图预览不等于可用指引。无GPS保持地图前台并返回无定位，不等于连接断开。
- set_phone_navigation_view只改变显示：zoom=0.125–8，1为级别16；offset_east_m/offset_north_m以本次有效GCJ02位置为原点，不累计。优先GPS、其次有效粗定位；无位置则失败。map_viewport返回实际中心、范围及request_id；结果未知读同来源核对，勿重发。瓦片未加载完可读新帧。手机截图不可用于robot_goal_pixel。
"""


def create_server(runtime):
    async def list_tools(ctx, params):
        return ListToolsResult(tools=[Tool(
            name=name, description=definition["description"], inputSchema=definition["inputSchema"],
            annotations=ToolAnnotations(readOnlyHint=definition["read_only"],
                                        destructiveHint=not definition["read_only"],
                                        idempotentHint=definition["read_only"], openWorldHint=False))
            for name, definition in TOOLS.items()])

    async def call_tool(ctx, params):
        data, images = await runtime.call(params.name, params.arguments or {})
        content = [TextContent(type="text", text=json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")))]
        content.extend(ImageContent(type="image", data=frame["data"], mimeType=frame["mime_type"])
                       for frame in images)
        return CallToolResult(content=content, isError=not bool(data.get("ok")))

    return Server("longan-robot", version="1.0.0", instructions=INSTRUCTIONS,
                  get_tool_input_schema=lambda name: TOOLS.get(name, {}).get("inputSchema"),
                  on_list_tools=list_tools, on_call_tool=call_tool)


async def serve():
    loop = asyncio.get_running_loop()
    task = asyncio.current_task()
    stopping = False

    def request_shutdown():
        nonlocal stopping
        if not stopping:
            stopping = True
            task.cancel()

    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, request_shutdown)
    runtime = RobotRuntime(os.getenv("VLN_MOTION_BACKEND", "lidar"),
                           task_id=os.getenv("LONGAN_NAVIGATION_TASK_ID"))
    server = create_server(runtime)
    # MCP's generic AsyncFile reader waits in a non-cancellable readline worker.
    # A pipe that stays open after SIGTERM would delay owner cancellation forever.
    # asyncio's pipe reader is cancellable and needs no per-read worker thread.
    reader = asyncio.StreamReader(limit=2 ** 20)
    pipe = os.fdopen(os.dup(sys.stdin.fileno()), "rb", buffering=0)
    pipe_transport, _ = await loop.connect_read_pipe(lambda: asyncio.StreamReaderProtocol(reader), pipe)

    class Input:
        def __aiter__(self):
            return self

        async def __anext__(self):
            line = await reader.readline()
            if not line:
                raise StopAsyncIteration
            return line.decode("utf-8", errors="replace")

    try:
        async with stdio_server(stdin=Input()) as (read_stream, write_stream):
            await server.run(read_stream, write_stream, server.create_initialization_options())
    finally:
        stopping = True
        pipe_transport.close()
        with anyio.CancelScope(shield=True):
            await runtime.close()
        for sig in (signal.SIGTERM, signal.SIGINT):
            loop.remove_signal_handler(sig)


def main():
    try:
        asyncio.run(serve())
    except (asyncio.CancelledError, KeyboardInterrupt):
        pass


if __name__ == "__main__":
    main()
