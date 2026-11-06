"""Small, model-independent tool contract shared by MCP and the CLI."""
from __future__ import annotations

import math
from jsonschema import Draft202012Validator


SOURCES = ["map_fused", "map_grid", "phone", "phone_hd", "pocket3", "pocket3_hd",
           "depth", "color", "gps", "route", "route_map", "route_screen", "camera_state"]
ID = {"type": "string", "pattern": "^[A-Za-z0-9_-]{1,80}$"}
NUMBER = {"type": "number"}
REASON = {"type": "string", "minLength": 1, "maxLength": 500}
BINDING = {"request_id": ID, "observation_token": ID, "reason": REASON}
POINT = {"waypoint_id": ID, "x": NUMBER, "y": NUMBER, "u": NUMBER, "v": NUMBER,
         "yaw_deg": NUMBER}

PHONE_POINT = {"type": "object", "properties": {
    "longitude": {"type": "number", "minimum": -180, "maximum": 180},
    "latitude": {"type": "number", "minimum": -90, "maximum": 90},
    "name": {"type": "string", "maxLength": 256}},
    "required": ["longitude", "latitude"], "additionalProperties": False}


def spec(description, properties, required=(), read_only=False):
    return {"description": description, "read_only": read_only,
            "inputSchema": {"type": "object", "properties": properties,
                            "required": list(required), "additionalProperties": False}}


TOOLS = {
    "set_phone_navigation_view": spec(
        "调整手机地图并返回匹配截图，不改目标或移动机器人。zoom=1为基准；东/北偏移相对本次有效GCJ02位置，不累计，优先GPS其次粗定位。无位置返回失败。结果未知读route_map/route_screen核对map_viewport.request_id，勿重发；图片可用不代表导航可用。",
        {"request_id": ID, "zoom": {"type": "number", "minimum": .125, "maximum": 8, "default": 1},
         "offset_east_m": {"type": "number", "minimum": -50000, "maximum": 50000, "default": 0},
         "offset_north_m": {"type": "number", "minimum": -50000, "maximum": 50000, "default": 0},
         "source": {"type": "string", "enum": ["route_map", "route_screen"], "default": "route_map"}},
        ["request_id"]),
    "set_phone_navigation_target": spec(
        "设置已核验GCJ02终点及最多8个有序途经点，不移动机器人。start_navigation=true请求步行导航，默认false仅设目标。读route核对target_request_id、目标及ok/fresh/navigable；受理不等于已定位或到达。未知结果读手机状态，勿换ID重发。",
        {"request_id": ID, "coordinate_system": {"type": "string", "enum": ["gcj02"]},
         "destination": PHONE_POINT,
         "waypoints": {"type": "array", "items": PHONE_POINT, "maxItems": 8},
         "start_navigation": {"type": "boolean", "default": False}},
        ["request_id", "coordinate_system", "destination"]),
    "robot_status": spec(
        "只读缓存位姿、进度和waypoint_queue，不取图。detail=true附传感器状态；受理不等于到达。",
        {"detail": {"type": "boolean", "default": False}}, read_only=True),
    "robot_observe": spec(
        "读取1–3个必要来源及新鲜度，同次返回文字和原生图片；include_state=true附机器人状态。"
        "phone/phone_hd看局部细节；map_fused看广域及远距离空间关系，蓝色ROBOT为机器人、箭头为朝向。"
        "结合视觉细节、雷达广视角和远距离信息、手机导航规划终点和中间点，依据充分尽量长距离规划。可以选点选在地图外，使用有依据的map x/y；像素目标须在本帧geometry内，用原生u/v和observation_token，不用界面显示像素。"
        "route为文字导航，route_map/route_screen为手机地图/界面，不能当雷达目标图。"
        "按ok/fresh及导航navigable判断可用性。map_grid和Pocket 3暂不可用。",
        {"sources": {"type": "array", "items": {"type": "string", "enum": SOURCES},
                     "minItems": 1, "maxItems": 3, "uniqueItems": True},
         "include_state": {"type": "boolean", "default": False}}, ["sources"], True),
    "robot_move": spec(
        "仅direct：归一化摇杆lx右移、ly前进、rx右转，范围[-1,1]，死区0.15，非米/秒；duration_s=0.1–5，截止归零。使用绑定token和唯一request_id，未知查原ID；不能从lidar自动切换。",
        {**BINDING, **{k: {"type": "number", "minimum": -1, "maximum": 1} for k in ("lx", "ly", "rx")},
         "duration_s": {"type": "number", "minimum": 0.1, "maximum": 5}},
        [*BINDING, "lx", "ly", "rx", "duration_s"]),
    "robot_goal": spec(
        "仅lidar：提交map绝对x/y米制目标，替换旧目标并清空队列；yaw_deg可选，从+X逆时针。坐标有可靠依据可在图外，不能传经纬度。无需token或预检；返回受理后继续任务观察，不等待到达。",
        {**BINDING, "x": NUMBER, "y": NUMBER, "yaw_deg": NUMBER}, ["request_id", "reason", "x", "y"]),
    "robot_goal_pixel": spec(
        "仅lidar：结合视觉细节、雷达广视角与远距离信息、手机导航判断目标，再用本帧map_fused图片的原生u/v+token定位，由工具按当前geometry换算；替换目标并清空队列。像素须在绘图区内，不二次缩放、不用客户端显示像素或旧帧参数。可以选点选在地图外，但须改用有依据的map x/y；手机/相机像素和经纬度不能直接作目标。未知区域不当空闲，仍遵守底层避障和停止约束。",
        {**BINDING, "u": NUMBER, "v": NUMBER, "yaw_deg": NUMBER}, [*BINDING, "u", "v"]),
    "robot_set_final": spec(
        "设置终点；clear_intermediates必填：true清空中间点重置路线，false保留未完成点及顺序，正在执行的保留点不中断。模型按路线约束选择。提供唯一waypoint_id和map x/y，或当前雷达模型图原生u/v+本帧token；无终点时暂存点须用false开始。",
        {**BINDING, **POINT, "clear_intermediates": {
            "type": "boolean", "description": "Explicit route choice: true clears prior intermediates; false retains them in order."}},
        ["request_id", "reason", "waypoint_id", "clear_intermediates"]),
    "robot_append_final": spec(
        "原子追加新终点：保留已有中间点顺序，将未完成旧终点移为最后一个中间点，再设新终点；当前点身份及执行不中断。无旧终点时直接设置，已完成旧终点不重复经过。提供唯一waypoint_id和map x/y，或当前雷达模型图原生u/v+本帧token；转换后最多4个中间点，超限或ID重复整次拒绝。旧服务不支持时拒绝，不拆成多步。",
        {**BINDING, **POINT}, ["request_id", "reason", "waypoint_id"]),
    "robot_add_waypoint": spec(
        "添加必要中间点，最多4个。唯一waypoint_id；map x/y或当前雷达模型图原生u/v+本帧token。before_id插到指定中间点之前，省略则追加；无终点时暂存不执行。普通局部避障交给雷达。",
        {**BINDING, **POINT, "before_id": ID}, ["request_id", "reason", "waypoint_id"]),
    "robot_remove_waypoints": spec(
        "按已知ID原子删除未完成中间点，其他顺序保留；删除当前点则切到下一点。不能删除终点。ID/顺序见waypoint_queue，未知回执查原request_id。",
        {**BINDING, "ids": {"type": "array", "items": ID, "minItems": 1,
                             "maxItems": 4, "uniqueItems": True}}, ["request_id", "reason", "ids"]),
    "robot_query": spec(
        "查询原request_id的回执/进度，不发运动。超时或结果未知时使用；未知不等于拒绝。",
        {"request_id": ID}, ["request_id"], True),
    "robot_stop": spec(
        "取消本会话已知运动和队列，不解除手柄、急停或显式暂停。结束任务必须调用并按真实回执报告。",
        {"reason": REASON}, ["reason"]),
    "robot_camera": spec(
        "Pocket 3暂时禁用，用户明确恢复前不得调用。恢复后pan_deg/tilt_deg为设备绝对角，非机身方向；不移动底盘。",
        {"request_id": ID, "pan_deg": NUMBER, "tilt_deg": NUMBER,
         "resolution": {"type": "string", "enum": ["low", "hd"]}},
        ["request_id", "pan_deg", "tilt_deg", "resolution"]),
}

for _point_tool in ("robot_set_final", "robot_append_final", "robot_add_waypoint"):
    TOOLS[_point_tool]["inputSchema"]["oneOf"] = [
        {"required": ["x", "y"], "not": {"anyOf": [{"required": ["u"]}, {"required": ["v"]}]}},
        {"required": ["u", "v", "observation_token"], "not": {"anyOf": [{"required": ["x"]}, {"required": ["y"]}]}},
    ]


def validate(name, arguments):
    if name not in TOOLS:
        raise ValueError("unknown_tool")
    Draft202012Validator(TOOLS[name]["inputSchema"]).validate(arguments)
    if name in {"robot_set_final", "robot_append_final", "robot_add_waypoint"}:
        coordinates = {key for key in ("x", "y", "u", "v") if key in arguments}
        if coordinates not in ({"x", "y"}, {"u", "v"}):
            raise ValueError("provide_exactly_one_coordinate_pair: x/y or u/v")

    def finite(value):
        if isinstance(value, float) and not math.isfinite(value):
            raise ValueError("non_finite_number")
        if isinstance(value, dict):
            for item in value.values():
                finite(item)
        elif isinstance(value, list):
            for item in value:
                finite(item)
    finite(arguments)
