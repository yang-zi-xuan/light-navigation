"""Small, model-independent tool contract shared by MCP and the CLI.

Format limits live here, in the schema the model receives, so the manual can
stay about judgement rather than syntax.
"""
from __future__ import annotations

import math
from jsonschema import Draft202012Validator

from .arm_control import ARM_STEP_MAX_TRANSLATION_M, ARM_STEP_MAX_TURN_DEG
from .model_projection import default_status_sections, status_sections
from .motion_plan import calibration
from .navigation_manual import tool_description
from .pocket_camera import active_pocket_camera
from .robot_controller import CONTROLLERS, active_controller, arm_enabled


# Hand speed ceiling of robot_arm_move: the default and the most a request may ask for.
# arm_plan.py plans with the same two numbers (kept apart so this module needs no numpy).
ARM_DEFAULT_SPEED_M_S, ARM_MAX_SPEED_M_S = 0.15, 0.3
BASE_SOURCES = ["map_fused", "phone", "phone_hd", "depth", "color", "route", "route_map", "route_screen"]
# Only the active Pocket camera's sources and tools are offered (see pocket_camera).
POCKET_SOURCES = {"pocket4": ["pocket4", "pocket4_hd", "camera_state"], "none": []}
ID = {"type": "string", "pattern": "^[A-Za-z0-9_-]{1,80}$"}
NUMBER = {"type": "number"}


def described(schema, text):
    return {**schema, "description": text}


REQUEST_ID = described(ID, "本会话唯一的请求 ID；重发同一 ID 只返回原回执，不会重复执行。")
REASON = {"type": "string", "minLength": 1, "maxLength": 500, "description": "一句关键依据。"}
TOKEN = described(ID, "robot_status 或 robot_observe 返回的 observation_token。直控必填。")
BINDING = {"request_id": REQUEST_ID, "observation_token": TOKEN, "reason": REASON}
WAYPOINT_ID = described(ID, "队列内唯一的点 ID，雷达重启后保持不变。")
MAP_X = described(NUMBER, "map 绝对坐标 x，米。")
MAP_Y = described(NUMBER, "map 绝对坐标 y，米。")
YAW_DEG = described(NUMBER, "可选终点朝向，从 map +X 逆时针的角度；省略则不限制朝向。只在点作为终点时生效，中间点经过时不对朝向。")
POINT = {"waypoint_id": WAYPOINT_ID, "x": MAP_X, "y": MAP_Y, "yaw_deg": YAW_DEG}


def amount(text):
    return {"type": "number", "minimum": -100, "maximum": 100, "description": text}


def press_evidence_tool(description):
    pixel = {"type": "array", "items": {"type": "number", "minimum": 0}, "minItems": 2, "maxItems": 2}
    tool = spec(description, {
        "phase": {"enum": ["before", "press", "after"]},
        "target_label": {"type": "string", "minLength": 1, "maxLength": 64,
                         "description": "before 时填写实际键标，如 5。"},
        "image_id": described(ID, "robot_observe 返回的同一相机、同一分辨率的本阶段新帧。"),
        "key_center_px": described(pixel, "画面中目标键中心 [u,v]。"),
        "key_radius_px": {"type": "number", "minimum": 1, "description": "投影键面的内切半径，像素。"},
        "tip_px": described(pixel, "按住时可见的指尖落点 [u,v]。"),
        "attempt_id": described(ID, "before 返回的本会话验收编号。"),
        "arm_request_id": described(ID, "press 用实际按压请求 ID，after 用同臂撤手请求 ID。须先查到轨迹完成。"),
        "tracking": {"type": "object", "additionalProperties": False,
                     "description": "可选纸面形变观测：一处靠近键且始终可见的纹理，加周围四处独立刚性参考。均使用 before 图的像素。",
                     "properties": {"mark_px": pixel, "references_px": {"type": "array", "items": pixel,
                                    "minItems": 4, "maxItems": 4}}, "required": ["mark_px", "references_px"]},
    }, ["phase", "image_id"], read_only=True)
    # Keep the root an object for clients that drop top-level allOf tools.
    tool["inputSchema"].update({
        "if": {"properties": {"phase": {"const": "before"}}},
        "then": {"required": ["target_label", "key_center_px", "key_radius_px"]},
        "else": {"required": ["attempt_id", "arm_request_id"],
                 "if": {"properties": {"phase": {"const": "press"}}},
                 "then": {"required": ["key_center_px", "key_radius_px", "tip_px"]}}})
    return tool


def _speed(value):
    return ("%.2f" % value).rstrip("0").rstrip(".") if value != int(value) else "%.1f" % value


def move_segment(controller):
    """One robot_move segment; the speed limits are those of the selected controller."""
    limit = calibration(controller)["max"]
    top_speed = max(limit["forward_m_s"], limit["backward_m_s"], limit["lateral_m_s"])
    top_turn = math.ceil(limit["turn_deg_s"] - 1e-9)
    return {
        "type": "object", "additionalProperties": False,
        "properties": {
            "forward_m": amount("前进米数，负值后退。"),
            "left_m": amount("向左横移米数，负值向右。"),
            "turn_deg": {"type": "number", "minimum": -720, "maximum": 720,
                         "description": "转向度数，正值左转（逆时针）、负值右转，与 yaw_deg 同向。"},
            "speed_m_s": {"type": "number", "exclusiveMinimum": 0, "maximum": top_speed,
                          "description": "可选，平移速度 m/s；省略时按上限：前进 %s、后退 %s、横移 %s。" % (
                              _speed(limit["forward_m_s"]), _speed(limit["backward_m_s"]),
                              _speed(limit["lateral_m_s"]))},
            "turn_speed_deg_s": {"type": "number", "exclusiveMinimum": 0, "maximum": top_turn,
                                 "description": "可选，转向速度 °/s；省略时按上限约 %d°/s。" % round(limit["turn_deg_s"])}},
        "anyOf": [{"required": ["forward_m"]}, {"required": ["left_m"]}, {"required": ["turn_deg"]}],
        "description": "一段动作。同一段里给的几项同时进行、同时结束：只给一项就是直走、横移或原地转，前进加转向是一段弧线。"}


PHONE_POINT = {"type": "object", "properties": {
    "longitude": {"type": "number", "minimum": -180, "maximum": 180},
    "latitude": {"type": "number", "minimum": -90, "maximum": 90},
    "name": {"type": "string", "maxLength": 256}},
    "required": ["longitude", "latitude"], "additionalProperties": False}


STATUS_SECTION_TEXT = {
    "readiness": "分别检查运控、雷达、手臂挂载和当前相机画面，给出缺项与下一步；灵巧手另查 inspire_dfq_state",
    "pose": "位姿、定位和雷达是否可用",
    "queue": "目标、队列和进度",
    "control": "运控出口、直控和手柄接管",
    "arm": "两只手的末端位姿和是否被保持",
    "arm_joints": "腰和双臂的关节角、由实测关节角算出的手部位姿",
    "sensors": "各传感器是否有新数据",
    "diagnostics": "各数据的时效和内部标识",
}


def status_sections_description(arm=False):
    """What each part of robot_status holds, and what is returned when none is named."""
    parts = "；".join("`{}` {}".format(name, STATUS_SECTION_TEXT[name]) for name in status_sections(arm))
    return "本次要看的部分，越少越短：{}。不传时返回 {}。".format(
        parts, "、".join("`{}`".format(name) for name in default_status_sections(arm)))


def spec(description, properties, required=(), read_only=False):
    return {"description": description, "read_only": read_only,
            "inputSchema": {"type": "object", "properties": properties,
                            "required": list(required), "additionalProperties": False}}


def catalogue(camera=None, controller=None):
    """Sources and tool specs offered to the model for one camera setting and controller."""
    camera = camera or active_pocket_camera()
    if camera not in POCKET_SOURCES:
        raise ValueError("unknown Pocket camera: " + str(camera))
    controller = controller or active_controller()
    if controller not in CONTROLLERS:
        raise ValueError("unknown controller: " + str(controller))
    sources = BASE_SOURCES[:3] + POCKET_SOURCES[camera] + BASE_SOURCES[3:]
    arm = arm_enabled(controller)

    def describe(name):
        return tool_description(name, camera, controller)

    tools = {
        "set_phone_navigation_view": spec(
            describe("set_phone_navigation_view"),
            {"request_id": REQUEST_ID,
             "zoom": {"type": "number", "minimum": .125, "maximum": 8, "default": 1, "description": "缩放倍数，1 为基准。"},
             "offset_east_m": {"type": "number", "minimum": -50000, "maximum": 50000, "default": 0,
                               "description": "视图向东平移的米数，相对手机当前位置，不累计。"},
             "offset_north_m": {"type": "number", "minimum": -50000, "maximum": 50000, "default": 0,
                                "description": "视图向北平移的米数，相对手机当前位置，不累计。"},
             "source": {"type": "string", "enum": ["route_map", "route_screen"], "default": "route_map",
                        "description": "截图来源：地图截图或完整导航界面。"}},
            ["request_id"]),
        "set_phone_navigation_target": spec(
            describe("set_phone_navigation_target"),
            {"request_id": REQUEST_ID,
             "coordinate_system": {"type": "string", "enum": ["gcj02"], "description": "只支持 gcj02。"},
             "destination": {**PHONE_POINT, "description": "目的地的 GCJ02 经纬度，可带名称。"},
             "waypoints": {"type": "array", "items": PHONE_POINT, "maxItems": 8, "description": "最多 8 个有序途经点。"},
             "start_navigation": {"type": "boolean", "default": False, "description": "true 发起步行导航，false 只设置目标。"}},
            ["request_id", "coordinate_system", "destination"]),
        "robot_status": spec(
            describe("robot_status"),
            {"sections": {"type": "array", "items": {"type": "string", "enum": list(status_sections(arm))},
                          "minItems": 1, "uniqueItems": True, "description": status_sections_description(arm)}},
            read_only=True),
        "robot_observe": spec(
            describe("robot_observe"),
            {"sources": {"type": "array", "items": {"type": "string", "enum": sources},
                         "minItems": 1, "maxItems": 3, "uniqueItems": True,
                         "description": "本次要看的来源，1–3 个；越少越快。"},
             "include_state": {"type": "boolean", "default": False, "description": "附位姿、队列和进度。"}}, ["sources"], True),
        "robot_locate_point": spec(
            describe("robot_locate_point"),
            {"point_kind": {"type": "string", "enum": ["static_target", "held_fingertip"],
                            "description": "static_target 用于固定面板上的点；held_fingertip 用于保持的指尖。"},
             "views": {"type": "array", "minItems": 2, "maxItems": 8,
                       "items": {"type": "object", "additionalProperties": False,
                                 "properties": {"image_id": described(ID, "该张观测 JPEG 的 image_id。"),
                                                "u": {"type": "number", "minimum": 0, "description": "从图左缘向右的像素。"},
                                                "v": {"type": "number", "minimum": 0, "description": "从图上缘向下的像素。"}},
                                 "required": ["image_id", "u", "v"]}}},
            ["point_kind", "views"], read_only=True),
        "robot_move": spec(
            describe("robot_move"),
            {**BINDING, "segments": {
                "type": "array", "minItems": 1, "maxItems": 3, "items": move_segment(controller),
                "description": "1–3 段，按顺序连续执行，段与段之间不停；最后一段结束才停下。"}},
            [*BINDING, "segments"]),
        "robot_relative_goal": spec(
            describe("robot_relative_goal"),
            {**BINDING, "method": {"type": "string", "enum": ["lidar", "direct"]},
             "forward_m": amount("机身前向位移，负值后退，省略为 0 米。"),
             "left_m": amount("机身左向位移，负值向右，省略为 0 米。"),
             "speed_m_s": described(move_segment(controller)["properties"]["speed_m_s"],
                                    "仅直控可指定平移速度，单位为米每秒。")},
            ["request_id", "reason", "method"]),
        "robot_goal": spec(
            describe("robot_goal"),
            {**BINDING, "x": MAP_X, "y": MAP_Y, "yaw_deg": YAW_DEG}, ["request_id", "reason", "x", "y"]),
        "robot_set_final": spec(
            describe("robot_set_final"),
            {**BINDING, **POINT, "clear_intermediates": {
                "type": "boolean", "description": "true 清空已有中间点重排路线；false 保留未完成中间点及当前执行。"}},
            ["request_id", "reason", "waypoint_id", "x", "y", "clear_intermediates"]),
        "robot_append_final": spec(
            describe("robot_append_final"),
            {**BINDING, **POINT}, ["request_id", "reason", "waypoint_id", "x", "y"]),
        "robot_add_waypoint": spec(
            describe("robot_add_waypoint"),
            {**BINDING, **POINT, "before_id": described(ID, "插入到这个未完成中间点之前；省略则追加到末尾。")},
            ["request_id", "reason", "waypoint_id", "x", "y"]),
        "robot_remove_waypoints": spec(
            describe("robot_remove_waypoints"),
            {**BINDING, "ids": {"type": "array", "items": ID, "minItems": 1,
                                 "maxItems": 4, "uniqueItems": True, "description": "要删除的未完成中间点 ID，最多 4 个，原子执行。"}},
            ["request_id", "reason", "ids"]),
        "robot_query": spec(
            describe("robot_query"),
            {"request_id": described(ID, "原运动、队列或直控请求的 ID。")}, ["request_id"], True),
        "robot_stop": spec(
            describe("robot_stop"),
            {"reason": REASON}, ["reason"]),
    }
    if arm_enabled(controller):
        tools["robot_observe"]["inputSchema"]["properties"]["press_target_label"] = {
            "type": "string", "minLength": 1, "maxLength": 64,
            "description": "按键验收时填键标（如 5），取手机或 Pocket 4 画面时同步采样该键的独立开关。"}
        tools["robot_check_press"] = press_evidence_tool(describe("robot_check_press"))
        coordinate = lambda axis: {"type": "number", "minimum": -2, "maximum": 2, "description": axis}  # noqa: E731
        tools["robot_arm_move"] = spec(
            describe("robot_arm_move"),
            {"request_id": REQUEST_ID, "reason": REASON,
             "side": {"type": "string", "enum": ["left", "right"], "description": "移动哪只手。"},
             "x": coordinate("机身坐标 x，米，向前为正；relative=true 时是向前的位移。"),
             "y": coordinate("机身坐标 y，米，向左为正；relative=true 时是向左的位移。"),
             "z": coordinate("机身坐标 z，米，向上为正，原点在骨盆中心；relative=true 时是向上的位移。"),
             "roll_deg": described(NUMBER, "绕机身 +X 轴的横滚角，单位为度。三个姿态角需一起给出。"),
             "pitch_deg": described(NUMBER, "绕机身 +Y 轴的俯仰角，单位为度。"),
             "yaw_deg": described(NUMBER, "绕机身 +Z 轴的偏航角，单位为度。按固定轴 X、Y、Z 的顺序组合。"),
             "relative": {"type": "boolean", "default": False,
                          "description": "false 指定机身系绝对目标。true 在当前指令位姿上增加机身系位移，并绕机身固定轴旋转。"},
             "wait_for_arrival": {"type": "boolean", "default": True,
                                  "description": "设为 false 时轨迹受理后立即返回，可接着调用 robot_arm_step 调整站位。"},
             "speed_m_s": {"type": "number", "exclusiveMinimum": 0, "maximum": ARM_MAX_SPEED_M_S,
                           "description": "可选，手的移动速度上限 m/s，省略时 %s；关节转速另有上限，"
                                          "实际常比它慢，回执的 duration_s 是实际用时。" % _speed(ARM_DEFAULT_SPEED_M_S)}},
            ["request_id", "reason", "side", "x", "y", "z"])
        angles = ("roll_deg", "pitch_deg", "yaw_deg")
        tools["robot_arm_move"]["inputSchema"]["dependentRequired"] = {
            angle: [other for other in angles if other != angle] for angle in angles}
        move_properties = tools["robot_arm_move"]["inputSchema"]["properties"]
        vector = {"type": "array", "minItems": 3, "maxItems": 3}
        tools["robot_arm_preview"] = spec(describe("robot_arm_preview"), {
            "side": {"type": "string", "enum": ["left", "right"]},
            "index_angle": {"type": "integer", "minimum": 0, "maximum": 1000,
                            "description": "同侧因时手 inspire_dfq_state 最新实测 positions[3]。"},
            "target": {**vector, "items": {"type": "number", "minimum": -2, "maximum": 2},
                       "description": "食指尖的骨盆系目标 [前, 左, 上]，米；省略仅查询当前指尖。"},
            "approach_body": {**vector, "items": {"type": "number", "minimum": -1, "maximum": 1},
                              "description": "指尖指向目标的方向向量，例如正前方 [1,0,0]，与三个掌姿角互斥。"},
            **{key: move_properties[key] for key in (*angles, "speed_m_s")},
        }, ["side", "index_angle"], read_only=True)
        preview_schema = tools["robot_arm_preview"]["inputSchema"]
        preview_schema["dependentRequired"] = {
            **{angle: ["target", *(other for other in angles if other != angle)] for angle in angles},
            "approach_body": ["target"], "speed_m_s": ["target"]}
        preview_schema["not"] = {"required": ["roll_deg", "approach_body"]}
        tools["robot_arm_step"] = spec(
            describe("robot_arm_step"),
            {"request_id": REQUEST_ID, "reason": REASON,
             "forward_m": {"type": "number", "minimum": -ARM_STEP_MAX_TRANSLATION_M,
                           "maximum": ARM_STEP_MAX_TRANSLATION_M, "default": 0,
                           "description": "机身前向位移，单位米，负值后退。"},
             "left_m": {"type": "number", "minimum": -ARM_STEP_MAX_TRANSLATION_M,
                        "maximum": ARM_STEP_MAX_TRANSLATION_M, "default": 0,
                        "description": "机身左向位移，单位米，负值向右。"},
             "turn_deg": {"type": "number", "minimum": -ARM_STEP_MAX_TURN_DEG,
                          "maximum": ARM_STEP_MAX_TURN_DEG, "default": 0,
                          "description": "相对机身的转角，单位度，正值左转，负值右转。"}},
            ["request_id", "reason"])
        tools["robot_arm_release"] = spec(
            describe("robot_arm_release"),
            {"request_id": REQUEST_ID, "reason": REASON}, ["request_id", "reason"])
    if camera == "pocket4":
        tools["set_pocket4_view"] = spec(
            describe("set_pocket4_view"),
            {"request_id": REQUEST_ID,
             "pan_deg": described(NUMBER, "云台水平角，度；正值向左、负值向右，0 为机身正前方，范围见 camera_state。"),
             "tilt_deg": described(NUMBER, "云台俯仰角，度；正值抬头、负值低头，0 为水平，范围见 camera_state。"),
             "zoom": {"type": "number", "exclusiveMinimum": 0,
                      "description": "变焦倍数，范围见 camera_state；relative=true 时为当前倍数的乘数。"},
             "relative": {"type": "boolean", "default": False,
                          "description": "false 使用绝对角度和倍数；true 在当前角度上加偏移，变焦乘以 zoom。"},
             "image": {"type": "string", "enum": ["low", "hd", "none"], "default": "low",
                       "description": "到位后返回普通图、高清图，或不取图；只动相机，不动机器人。"}},
            ["request_id"])
        tools["set_pocket4_view"]["inputSchema"]["anyOf"] = [
            {"required": [axis]} for axis in ("pan_deg", "tilt_deg", "zoom")]
    tools["robot_relative_goal"]["inputSchema"]["anyOf"] = [
        {"required": ["forward_m"]}, {"required": ["left_m"]}]
    return sources, tools


ACTIVE_POCKET_CAMERA = active_pocket_camera()
ACTIVE_CONTROLLER = active_controller()
SOURCES, TOOLS = catalogue(ACTIVE_POCKET_CAMERA, ACTIVE_CONTROLLER)
MOVE_SEGMENT = move_segment(ACTIVE_CONTROLLER)


def validate(name, arguments, tools=None):
    tools = TOOLS if tools is None else tools
    if name not in tools:
        raise ValueError("unknown_tool")
    Draft202012Validator(tools[name]["inputSchema"]).validate(arguments)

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
