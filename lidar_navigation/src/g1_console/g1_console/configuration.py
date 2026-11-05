# 控制台配置入口：检查固定接口、显示预算和各图层的新鲜度阈值。
"""Load the console profile and validate bounded display settings."""

from pathlib import Path
import math
import re
import yaml

BUDGET_DEFAULTS = {
    "max_message_bytes": 8 * 1024 * 1024,  # 单条输入及序列化显示数据的字节上限。
    "max_points": 50000,  # 单层点云、路径与 Marker 点的数量上限。
    "max_markers": 2000,  # 单层 Marker 对象数量上限。
    "max_marker_updates": 2000,  # 单层待处理 Marker 增量队列上限。
    "tf_retry_seconds": 1.0,  # 缺失 TF 后的重试间隔，单位 s。
    "max_map_cells": 1000000,  # 单张栅格地图允许的格数上限。
    "max_layers": 24,  # profile 可声明的显示图层数上限。
    "max_clients": 4,  # 同时连接的只读 WebSocket 客户端上限。
    "display_hz": 20,  # 非点云状态、Marker 与曲线推送调度频率，单位 Hz。
    "max_pending_cloud_frames": 256,  # 所有点云层待转换 FIFO 的总帧数上限。
    "max_pending_cloud_bytes": 16 * 1024 * 1024,  # 待转换数据与元数据预算，单位 B。
    "max_stream_cloud_frames": 512,  # 所有点云层已转换发送历史的总帧数上限。
    "max_stream_cloud_bytes": 32 * 1024 * 1024,  # 发送历史数据与元数据预算，单位 B。
    "max_cloud_queue_seconds": 0.75,  # 转换完成后的发送排队期限及转换排队期限，单位 s。
    "max_unacked_displays": 2,  # 每客户端未确认批次数，限制在途数据量。
    "max_cloud_batch_frames": 64,  # 单个传输批次最多显示信封数，原始帧保持独立。
    "max_cloud_batch_bytes": 256 * 1024,  # 单批次点数据字节上限，元数据另受消息预算限制。
    "cloud_stream_bytes_per_second": 8 * 1024 * 1024,  # 客户端自适应点数据预算上限，单位 B/s。
    "client_ack_seconds": 0.75,  # 最旧未消费消息的等待阈值，单位 s，超限暂停发送等待确认。
    "client_timeout_seconds": 2.0,  # 单次 WebSocket 发送期限，单位 s。
    "state_stale_seconds": 1.0,  # 控制状态接收年龄的有效阈值，单位 s。
    "max_plot_topics": 12,  # 同时订阅的曲线话题数上限。
    "plot_max_hz": 30,  # 单个曲线话题的展平频率上限，单位 Hz。
    "plot_history_seconds": 60,  # 服务端曲线环形缓冲时长，单位 s。
    "plot_max_fields": 256,  # 单个曲线话题的可绘制字段数上限。
}


# 验证每个视图的背景和固定辅助几何，避免无界网格或动态 frame 被误画到原点。
def validate_scene(scene, fixed_frame, name):
    if not isinstance(scene, dict):
        raise ValueError(name + " must be a mapping")

    def color(value, field):
        if not isinstance(value, str) or not re.fullmatch(r"#[0-9a-fA-F]{6}", value):
            raise ValueError(name + "." + field + " must be a #RRGGBB color")

    def positive(value, field):
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0
        ):
            raise ValueError(name + "." + field + " must be a positive finite number")

    color(scene.get("background"), "background")
    grid = scene.get("grid")
    if not isinstance(grid, dict) or not isinstance(grid.get("visible"), bool):
        raise ValueError(name + ".grid.visible must be a boolean")
    color(grid.get("color"), "grid.color")
    alpha = grid.get("alpha")
    if isinstance(alpha, bool) or not isinstance(alpha, (int, float)) or not 0 <= alpha <= 1:
        raise ValueError(name + ".grid.alpha must be between 0 and 1")
    positive(grid.get("cell_size_m"), "grid.cell_size_m")
    count = grid.get("cell_count")
    if isinstance(count, bool) or not isinstance(count, int) or not 1 <= count <= 1000:
        raise ValueError(name + ".grid.cell_count must be an integer between 1 and 1000")
    axes = scene.get("axes")
    if not isinstance(axes, list) or len(axes) > 8:
        raise ValueError(name + ".axes must contain at most 8 fixed axes")
    for axis in axes:
        if not isinstance(axis, dict) or axis.get("frame") not in (fixed_frame, "<Fixed Frame>"):
            raise ValueError(name + ".axes.frame requires a separate TF layer for dynamic frames")
        positive(axis.get("length_m"), "axes.length_m")
        positive(axis.get("radius_m"), "axes.radius_m")


# 读取 UTF-8 YAML，检查模式、目标和图层声明，补全预算默认值后返回配置字典。
def load_profile(path):
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("mode") != "observe":
        raise ValueError("profile.mode must be observe")
    for name in ("fixed_frame", "layers", "goals"):
        if name not in data:
            raise ValueError("profile is missing " + name)

    # 目标入口固定使用已配置的 Topic 和 frame。
    goals = data["goals"]
    if not isinstance(goals, dict) or not isinstance(goals.get("enabled"), bool):
        raise ValueError("goals.enabled must be a boolean")
    if not isinstance(goals.get("topic"), str) or not goals["topic"].startswith("/"):
        raise ValueError("goals.topic must be an absolute ROS topic")
    if not isinstance(goals.get("frame"), str) or not goals["frame"]:
        raise ValueError("goals.frame must be a nonempty frame name")
    if not isinstance(data["fixed_frame"], str) or not data["fixed_frame"]:
        raise ValueError("fixed_frame must be a nonempty frame name")

    # 中间点队列入口默认关闭；开启时固定使用已配置的服务与状态 Topic。
    queue = goals.setdefault("queue", {"enabled": False})
    if not isinstance(queue, dict) or not isinstance(queue.get("enabled"), bool):
        raise ValueError("goals.queue.enabled must be a boolean")
    if queue["enabled"]:
        for key in ("service", "state_topic"):
            if not isinstance(queue.get(key), str) or not queue[key].startswith("/"):
                raise ValueError("goals.queue." + key + " must be an absolute ROS name")
        limit = queue.setdefault("max_intermediates", 4)
        if isinstance(limit, bool) or not isinstance(limit, int) or not 1 <= limit <= 4:
            raise ValueError("goals.queue.max_intermediates must be an integer from 1 to 4")

    # 先合并默认预算，再分别检查所有预算为正数、计数预算为整数。
    data["budgets"] = {**BUDGET_DEFAULTS, **data.get("budgets", {})}
    if any(
        isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0
        for v in data["budgets"].values()
    ):
        raise ValueError("all budget values must be positive finite numbers")
    for key in (
        "max_message_bytes",
        "max_points",
        "max_map_cells",
        "max_layers",
        "max_clients",
        "max_markers",
        "max_marker_updates",
        "max_pending_cloud_frames",
        "max_pending_cloud_bytes",
        "max_stream_cloud_frames",
        "max_stream_cloud_bytes",
        "max_unacked_displays",
        "max_cloud_batch_frames",
        "max_cloud_batch_bytes",
        "cloud_stream_bytes_per_second",
        "max_plot_topics",
        "plot_max_fields",
    ):
        if not isinstance(data["budgets"][key], int):
            raise ValueError(key + " must be an integer")
    if len(data["layers"]) > data["budgets"]["max_layers"]:
        raise ValueError("profile exceeds max_layers")
    if data["budgets"]["max_cloud_batch_frames"] > 64:
        raise ValueError("max_cloud_batch_frames exceeds protocol limit 64")

    # 图层 ID 用作订阅与显示缓存键，重复 ID 会覆盖其他图层，因此加载时直接拒绝。
    ids = [layer["id"] for layer in data["layers"]]
    if len(ids) != len(set(ids)):
        raise ValueError("layer ids must be unique")
    views = data.get("views", [])
    view_frames = {}
    for view in views:
        if not all(
            isinstance(view.get(key), str) and view[key] for key in ("id", "title", "fixed_frame")
        ):
            raise ValueError("each view requires id, title and fixed_frame")
        if view["id"] in view_frames:
            raise ValueError("view ids must be unique")
        view_frames[view["id"]] = view["fixed_frame"]
        if "scene" in view:
            validate_scene(view["scene"], view["fixed_frame"], view["id"] + ".scene")
    for layer in data["layers"]:
        if not all(k in layer for k in ("id", "topic", "type", "label")):
            raise ValueError("every layer requires id, topic, type, label")
        if views:
            if layer.get("view") not in view_frames:
                raise ValueError(layer["id"] + ".view must name a configured view")
            layer["fixed_frame"] = view_frames[layer["view"]]
        if layer["type"] == "livox_ros_driver2/msg/CustomMsg":
            if not isinstance(layer.get("source_frame"), str) or not layer["source_frame"]:
                raise ValueError(layer["id"] + ".source_frame must match driver frame_id")
        if "stale_seconds" in layer:
            value = layer["stale_seconds"]
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(layer["id"] + ".stale_seconds must be a positive finite number")
        # 默认隐藏的大数据图层仍然订阅和统计，用户手动打开后才解码渲染。
        if "default_visible" in layer and not isinstance(layer["default_visible"], bool):
            raise ValueError(layer["id"] + ".default_visible must be a boolean")
        style = layer.get("style", {})
        if style.get("tf_display_mode", "tf") not in ("tf", "axes"):
            raise ValueError(layer["id"] + ".tf_display_mode must be tf or axes")
        frames = style.get("tf_frames", [])
        if (
            not isinstance(frames, list)
            or len(frames) > 128
            or any(not isinstance(frame, str) or not frame for frame in frames)
            or len(set(frames)) != len(frames)
        ):
            raise ValueError(layer["id"] + ".tf_frames must contain at most 128 unique frame names")

    data.setdefault("advanced_url", "")
    data.setdefault("namespace", "/g1")
    data.setdefault("allowed_hosts", ["127.0.0.1:8875", "localhost:8875"])
    return data
