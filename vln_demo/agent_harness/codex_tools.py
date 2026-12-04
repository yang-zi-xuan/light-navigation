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
POCKET_SOURCES = {"pocket3": ["pocket3", "pocket3_hd", "camera_state"],
                  "pocket4": ["pocket4", "pocket4_hd", "camera_state"], "none": []}
ID = {"type": "string", "pattern": "^[A-Za-z0-9_-]{1,80}$"}
NUMBER = {"type": "number"}


def described(schema, text):
    return {**schema, "description": text}


REQUEST_ID = described(ID, "本会话唯一的请求 ID，相同 ID 和参数会去重。")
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


def _speed(value):
    return ("%.2f" % value).rstrip("0").rstrip(".") if value != int(value) else "%.1f" % value


def move_segment(controller):
    """One robot_move segment; the speed limits are those of the selected controller."""
    limit = calibration(controller)["max"]
    top_speed = max(limit["forward_m_s"], limit["backward_m_s"], limit["lateral_m_s"])
    top_turn = math.ceil(limit["turn_deg_s"] - 1e-9)
    segment = {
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

    if controller == "sonic":
        fields = segment["properties"]
        for axis in ("forward_m", "left_m"):
            fields[axis].update(minimum=-2, maximum=2)
        fields["turn_deg"].update(minimum=-180, maximum=180)
        fields["speed_m_s"].update(
            description="平移速度上限，单位 m/s。缺省 0.25，上限 0.4。")
        fields["turn_speed_deg_s"].update(
            maximum=limit["turn_deg_s"],
            description="转向速度上限，单位 °/s。缺省 25，上限约 57.3。")
        segment["description"] = (
            "相对该段实测起点的闭环位姿。平移合长不超过 2 米，转角不超过 180°。"
            "至少满足平移超过 4 厘米或转角超过 0.07 弧度。需要新鲜定位和沿途净空。")
    return segment


PHONE_POINT = {"type": "object", "properties": {
    "longitude": {"type": "number", "minimum": -180, "maximum": 180},
    "latitude": {"type": "number", "minimum": -90, "maximum": 90},
    "name": {"type": "string", "maxLength": 256}},
    "required": ["longitude", "latitude"], "additionalProperties": False}


STATUS_SECTION_TEXT = {
    "readiness": "服务摘要",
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
        "robot_move": spec(
            describe("robot_move"),
            {**BINDING, "segments": {
                "type": "array", "minItems": 1, "maxItems": 3, "items": move_segment(controller),
                "description": ("1–3 段，按顺序闭环执行，段间连续，末段到位后停步。"
                                if controller == "sonic" else
                                "1–3 段，按顺序连续执行，段与段之间不停；最后一段结束才停下。")}},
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
            {"request_id": described(ID, "原运动、队列、直控或 SONIC 手部请求的 ID。" if controller == "sonic"
                                     else "原运动、队列或直控请求的 ID。")}, ["request_id"], True),
        "robot_stop": spec(
            describe("robot_stop"),
            {"reason": REASON}, ["reason"]),
    }
    if arm_enabled(controller):
        coordinate = lambda axis: {"type": "number", "minimum": -2, "maximum": 2, "description": axis}  # noqa: E731
        tools["robot_arm_move"] = spec(
            describe("robot_arm_move"),
            {"request_id": described(ID, "本会话内每个新动作使用新 ID。相同 ID 和参数只提交一次。"), "reason": REASON,
             "side": {"type": "string", "enum": ["left", "right"], "description": "移动哪只手。"},
             "x": coordinate("机身坐标 x，米，向前为正；relative=true 时是向前的位移。"),
             "y": coordinate("机身坐标 y，米，向左为正；relative=true 时是向左的位移。"),
             "z": coordinate("机身坐标 z，米，向上为正，原点在骨盆中心；relative=true 时是向上的位移。"),
             "roll_deg": described(NUMBER, "绕机身 +X 轴的横滚角，单位为度。三个姿态角需一起给出。"),
             "pitch_deg": described(NUMBER, "绕机身 +Y 轴的俯仰角，单位为度。"),
             "yaw_deg": described(NUMBER, "绕机身 +Z 轴的偏航角，单位为度。按固定轴 X、Y、Z 的顺序组合。"),
             "relative": {"type": "boolean", "default": False,
                          "description": "false 指定机身系绝对目标。true 沿机身轴平移、绕机身轴旋转。通常以当前指令掌位为起点，替换运动时以停稳后的实测掌位为起点。"},
             "speed_m_s": {"type": "number", "exclusiveMinimum": 0, "maximum": ARM_MAX_SPEED_M_S,
                           "description": "可选，手的移动速度上限 m/s，省略时 %s；关节转速另有上限，"
                                          "实际速度可能更低。" % _speed(ARM_DEFAULT_SPEED_M_S)}},
            ["request_id", "reason", "side", "x", "y", "z"])
        angles = ("roll_deg", "pitch_deg", "yaw_deg")
        tools["robot_arm_move"]["inputSchema"]["dependentRequired"] = {
            angle: [other for other in angles if other != angle] for angle in angles}
        if controller == "sonic":
            from .spatial_waypoint import spatial_target_schema
            arm_input = tools["robot_arm_move"]["inputSchema"]
            arm_input["required"] = ["request_id", "reason", "side", "reference_point"]
            arm_input["properties"]["spatial_target"] = described(spatial_target_schema(),
                "按地图标记接近。发令时重测同侧指端，根据本次空间快照生成骨盆系绝对掌目标，并保持腕姿。")
            arm_input["if"] = {"required": ["spatial_target"]}
            arm_input["then"] = {"not": {"anyOf": [
                {"required": [field]} for field in ("x", "y", "z", "relative", *angles)]}}
            arm_input["else"] = {"required": ["x", "y", "z"]}
            tools["robot_query"]["inputSchema"]["properties"]["wait_timeout_s"] = {
                "type": "number", "minimum": 0, "maximum": 30, "default": 0,
                "description": "只读等待已有 SONIC 掌部请求的新反馈，单位秒。0 立即查询。等待期间沿用原目标。"}
            arm_input["properties"]["wait_timeout_s"] = {
                "type": "number", "minimum": 0, "maximum": 30, "default": 0,
                "description": "接纳后等待实测掌位到达的最长秒数。0 立即返回。超时返回实测误差进展；目标仍可查询或释放。"}
            arm_input["properties"]["speed_m_s"].update(
                maximum=0.6, description="可选，掌心移动速度上限，单位 m/s。省略时采用 SONIC 默认掌速。")
            arm_input["properties"]["reference_point"] = {
                "type": "string", "enum": ["sonic_palm"], "description": "SONIC 在腕部定义的虚拟参考点。"}
            arm_input["properties"]["relative"]["description"] = (
                "false 为骨盆系绝对目标。true 以该手的最新反馈为起点，沿骨盆轴平移及旋转。")
        else:
            tools["robot_arm_step"] = spec(
                describe("robot_arm_step"),
                {"request_id": ID, "reason": REASON,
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
            {"request_id": ID, "reason": REASON}, ["request_id", "reason"])
        if controller == "sonic":
            for name in ("robot_arm_move", "robot_arm_release"):
                tools[name]["inputSchema"]["properties"]["preview"] = {
                    "type": "boolean", "default": False,
                    "description": "true 将请求送给无电机输出的 SONIC 预演。预演接收合成关节反馈。"}
    if camera == "pocket3":
        tools.update({
            "robot_camera": spec(
                describe("robot_camera"),
                {"request_id": REQUEST_ID,
                 "pan_deg": described(NUMBER, "Pocket 3 云台水平角，度，绝对值：正值向右、负值向左，0 为机身正前方；范围见 camera_state。"),
                 "tilt_deg": described(NUMBER, "Pocket 3 云台俯仰角，度，绝对值：正值抬头、负值低头，0 为水平。"),
                 "resolution": {"type": "string", "enum": ["low", "hd", "both"],
                                "description": "到位后返回的画面：low 为 640×360，hd 为 1280×720，both 同方向各一张。"}},
                ["request_id", "pan_deg", "tilt_deg", "resolution"]),
            "set_pocket3_control": spec(
                describe("set_pocket3_control"),
                {"request_id": REQUEST_ID,
                 "control": {"type": "string", "enum": ["pan_deg", "tilt_deg", "zoom_ratio", "zoom_raw"],
                             "description": "一次只设一项：水平角、俯仰角、变焦倍数或变焦原始值。"},
                 "value": described(NUMBER, "目标值：角度用度，zoom_ratio 为 1–4 倍，zoom_raw 为整数（倍数×100）；须在 camera_state 给出的范围内，超出直接拒绝。")},
                ["request_id", "control", "value"]),
        })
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
    relative = tools["robot_relative_goal"]["inputSchema"]
    relative["anyOf"] = [{"required": ["forward_m"]}, {"required": ["left_m"]}]
    relative["if"] = {"properties": {"method": {"const": "direct"}}}
    relative["then"] = {"required": ["observation_token"]}
    relative["else"] = {"not": {"required": ["speed_m_s"]}}
    if controller == "sonic":
        # Only the direct route is one SONIC closed-loop step. A relative
        # LiDAR goal goes to map planning and retains its own distance range.
        segment = move_segment(controller)["properties"]
        relative["then"]["properties"] = {
            axis: {key: segment[axis][key] for key in ("minimum", "maximum")}
            for axis in ("forward_m", "left_m")}
        relative["properties"]["method"]["description"] = (
            "direct 按新鲜里程计闭环执行，平移合长须大于 0.04 米且不超过 2 米。"
            "lidar 根据定位换算地图目标并交给导航规划。")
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
