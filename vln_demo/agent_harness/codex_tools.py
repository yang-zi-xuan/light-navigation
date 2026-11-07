"""Small, model-independent tool contract shared by MCP and the CLI."""
from __future__ import annotations

import math
from jsonschema import Draft202012Validator


SOURCES = ["phone", "phone_hd", "pocket3", "pocket3_hd", "depth", "color",
           "route", "route_map", "route_screen", "camera_state"]
ID = {"type": "string", "pattern": "^[A-Za-z0-9_-]{1,80}$"}
NUMBER = {"type": "number"}
REASON = {"type": "string", "minLength": 1, "maxLength": 500}
BINDING = {"request_id": ID, "observation_token": ID, "reason": REASON}
POINT = {"waypoint_id": ID, "x": NUMBER, "y": NUMBER, "yaw_deg": NUMBER}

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
        "调整手机地图并返回匹配截图，不改目标、不移动机器人。zoom=1为基准；东/北偏移相对本次有效GCJ02位置，不累计，优先GPS其次粗定位，无位置则失败。结果未知读同来源route_map/route_screen核对map_viewport.request_id，勿重发；图片可用不代表导航可用。",
        {"request_id": ID, "zoom": {"type": "number", "minimum": .125, "maximum": 8, "default": 1},
         "offset_east_m": {"type": "number", "minimum": -50000, "maximum": 50000, "default": 0},
         "offset_north_m": {"type": "number", "minimum": -50000, "maximum": 50000, "default": 0},
         "source": {"type": "string", "enum": ["route_map", "route_screen"], "default": "route_map"}},
        ["request_id"]),
    "set_phone_navigation_target": spec(
        "设置已核验GCJ02终点及最多8个有序途经点，不移动机器人。start_navigation=true请求步行导航，默认false仅设目标。读route核对target_request_id、目标及ok/fresh/navigable；受理不等于已定位、规划成功或到达。结果未知读手机状态，勿换ID重发。",
        {"request_id": ID, "coordinate_system": {"type": "string", "enum": ["gcj02"]},
         "destination": PHONE_POINT,
         "waypoints": {"type": "array", "items": PHONE_POINT, "maxItems": 8},
         "start_navigation": {"type": "boolean", "default": False}},
        ["request_id", "coordinate_system", "destination"]),
    "robot_status": spec(
        "只读缓存位姿、进度和waypoint_queue，不取图。detail=true附传感器状态；受理不等于到达。",
        {"detail": {"type": "boolean", "default": False}}, read_only=True),
    "robot_observe": spec(
        "读取1–3个必要来源及新鲜度，同次返回文字和原生图片；include_state=true附状态。"
        "Pocket 3安装高度约离地1.55米，独立云台便于转动，可持续获取更广泛的信息；pocket3/pocket3_hd为普通/高清图，camera_state读云台与变焦状态。"
        "结合Pocket相机、手机和导航计算路线等信息规划终点及必要中间点，依据充分时尽量长距离规划。"
        "route为文字导航，route_map/route_screen为手机地图/界面；相机和手机地图像素不能直接作运动目标。"
        "按ok/fresh及导航navigable判断可用性；雷达负责底层规划、避障和跟踪。",
        {"sources": {"type": "array", "items": {"type": "string", "enum": SOURCES},
                     "minItems": 1, "maxItems": 3, "uniqueItems": True},
         "include_state": {"type": "boolean", "default": False}}, ["sources"], True),
    "robot_move": spec(
        "仅direct：归一化摇杆lx右移、ly前进、rx右转，范围[-1,1]，死区0.15，非米/秒；duration_s=0.1–5，截止归零。使用绑定token和唯一request_id，未知查原ID；不能从lidar自动切换。",
        {**BINDING, **{k: {"type": "number", "minimum": -1, "maximum": 1} for k in ("lx", "ly", "rx")},
         "duration_s": {"type": "number", "minimum": 0.1, "maximum": 5}},
        [*BINDING, "lx", "ly", "rx", "duration_s"]),
    "robot_goal": spec(
        "仅lidar：依据Pocket、手机和路线信息确定目标相对位移，按当前pose.yaw转到map坐标系后加pose.x/y，直接提交绝对x/y米制目标，无需查看雷达图。替换旧目标并清空队列；yaw_deg可选，从+X逆时针。坐标须有可靠依据，不能传经纬度或相机像素。无需token或预检；受理后继续任务观察，不等待到达。",
        {**BINDING, "x": NUMBER, "y": NUMBER, "yaw_deg": NUMBER}, ["request_id", "reason", "x", "y"]),
    "robot_set_final": spec(
        "设置终点；clear_intermediates必填：true清空中间点重置路线，false保留未完成点及顺序，保留点的当前执行不中断。提供唯一waypoint_id；相对位移按当前pose.yaw转到map后加pose.x/y，直接提交map x/y，无需查看雷达图；启动暂存中间点须用false。",
        {**BINDING, **POINT, "clear_intermediates": {
            "type": "boolean", "description": "Explicit route choice: true clears prior intermediates; false retains them in order."}},
        ["request_id", "reason", "waypoint_id", "x", "y", "clear_intermediates"]),
    "robot_append_final": spec(
        "原子追加新终点：保留中间点顺序，将未完成旧终点移为最后中间点，再设新终点，当前点及执行不中断。无旧终点则直接设置，已完成旧终点不重复经过。提供唯一waypoint_id；相对位移按当前pose.yaw转到map后加pose.x/y，直接提交map x/y，无需查看雷达图；转换后最多4个中间点。超限、ID重复或服务不支持时整次拒绝，不拆成多步。",
        {**BINDING, **POINT}, ["request_id", "reason", "waypoint_id", "x", "y"]),
    "robot_add_waypoint": spec(
        "添加必要中间点，最多4个。提供唯一waypoint_id；相对位移按当前pose.yaw转到map后加pose.x/y，直接提交map x/y，无需查看雷达图。before_id插到指定中间点之前，省略则追加；无终点时暂存不执行。普通局部避障交给雷达。",
        {**BINDING, **POINT, "before_id": ID}, ["request_id", "reason", "waypoint_id", "x", "y"]),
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
        "转动离地约1.55米的Pocket 3独立云台并读取转向后新图。云台便于转动，可持续获取更广泛的信息；pan水平扫视左右，tilt俯仰抬头或低头，roll横滚使画面倾斜且当前只读。pan_deg/tilt_deg为设备绝对角，非机身方向；内部检查实时可写范围并确认回读。resolution选low普通图、hd高清图或both两张。超时可能已生效，先读camera_state再决定；不移动底盘。",
        {"request_id": ID, "pan_deg": NUMBER, "tilt_deg": NUMBER,
         "resolution": {"type": "string", "enum": ["low", "hd", "both"]}},
        ["request_id", "pan_deg", "tilt_deg", "resolution"]),
    "set_pocket3_control": spec(
        "设置Pocket 3单个云台或变焦参数，不移动底盘。云台便于转动，可持续获取更广泛的信息；pan左右扫视，tilt俯仰看高低，roll横滚使画面倾斜且只读。先用robot_observe的camera_state读取当前值、可写范围和步长；pan_deg/tilt_deg为设备绝对角，zoom_ratio为倍率，zoom_raw为原生整数。受理不等于到位，随后读状态和新图核实；结果未知先读状态，不盲目重发。",
        {"request_id": ID, "control": {"type": "string", "enum": ["pan_deg", "tilt_deg", "zoom_ratio", "zoom_raw"]},
         "value": NUMBER}, ["request_id", "control", "value"]),
}


def validate(name, arguments):
    if name not in TOOLS:
        raise ValueError("unknown_tool")
    Draft202012Validator(TOOLS[name]["inputSchema"]).validate(arguments)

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
