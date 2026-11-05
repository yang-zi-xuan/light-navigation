# ROS/Web 边界：导航目标发布、显示缓存和 TF 对齐。
"""ROS topic boundary, with separate executors for goals and display traffic."""

from collections import deque
from concurrent.futures import Future
import json
import math
import queue as thread_queue
import threading
import time

import yaml
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformListener, TransformException
from .display import display_json, LIVOX_TYPE, SDF_TYPE
from .markers import MarkerStore
from .cloud_stream import CloudFrames

CLOUD_TYPES = {LIVOX_TYPE, "sensor_msgs/msg/PointCloud2"}


# 创建仅保留最新一帧的 BestEffort QoS，供连续传感器使用。
def sensor_qos():
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


QUEUE_OPERATIONS = {"add_intermediate": 1, "set_final": 2, "remove": 3, "clear": 4}


# 取队列消息中的 map 位姿；队列只写入 z 与 w 分量，yaw 因此为 2*atan2(z, w)。
def waypoint_json(waypoint):
    pose = waypoint.pose.pose
    return {
        "id": waypoint.id,
        "x": pose.position.x,
        "y": pose.position.y,
        "z": pose.position.z,
        "yaw": 2.0 * math.atan2(pose.orientation.z, pose.orientation.w),
    }


# 队列状态的网页副本：预览只保留段端点、地图版本和点数，不转发最多数万点的路线。
def queue_state_json(state):
    return {
        "session_id": state.session_id,
        "revision": int(state.revision),
        "generation": int(state.generation),
        "active_id": state.active_id,
        "completed": bool(state.completed),
        "reason": state.reason,
        "intermediates": [waypoint_json(item) for item in state.intermediates],
        "final": waypoint_json(state.final_goal) if state.has_final else None,
        "previews": [
            {
                "from_id": item.from_id,
                "to_id": item.to_id,
                "map_revision": int(item.map_revision),
                "points": len(item.points),
            }
            for item in state.previews
        ],
    }


class RosGateway(Node):
    """提供 ROS 图查询和受配置约束的导航目标发布，无机身控制接口。"""

    def __init__(self, profile):
        super().__init__("console_gateway", namespace=profile["namespace"])
        self.profile = profile
        self.goal_pub = None
        if profile["goals"]["enabled"]:
            self.goal_pub = self.create_publisher(PoseStamped, profile["goals"]["topic"], 1)
        # 队列服务调用在本节点 executor 线程内发起，HTTP 线程只提交任务并等待结果。
        self.queue_client = None
        self.queue_state = None
        self.queue_state_at = None
        self.queue_lock = threading.Lock()
        self.queue_jobs = thread_queue.Queue(maxsize=16)
        queue_config = profile["goals"].get("queue", {})
        if profile["goals"]["enabled"] and queue_config.get("enabled"):
            from plan_interfaces.msg import NavigationQueueState
            from plan_interfaces.srv import ManageWaypointQueue

            self.queue_client = self.create_client(ManageWaypointQueue, queue_config["service"])
            # 与队列节点的 reliable、transient_local、depth 1 发布者匹配，晚加入也能取得最新状态。
            self.create_subscription(
                NavigationQueueState,
                queue_config["state_topic"],
                self.on_queue_state,
                QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )
            self.create_timer(0.02, self.run_queue_jobs)

    def on_queue_state(self, message):
        state = queue_state_json(message)
        with self.queue_lock:
            self.queue_state, self.queue_state_at = state, time.monotonic()

    def queue_summary(self):
        """返回随状态包下发的队列摘要；未启用队列时为 None。"""
        if self.queue_client is None:
            return None
        with self.queue_lock:
            state, received = self.queue_state, self.queue_state_at
        return {
            "service_ready": self.queue_client.service_is_ready(),
            "state": state,
            "age_seconds": None if received is None else max(0.0, time.monotonic() - received),
        }

    def snapshot(self, owner=None):
        """状态明确表示网页用途，避免把网关存活写成机器人可控制。"""
        return {
            "available": False,
            "reason": "This deployment provides localization and navigation debugging only",
            "mode": "observe",
            "age_seconds": None,
            "can_control": False,
            "queue": self.queue_summary(),
        }

    def manage_queue(self, operation, waypoint_id="", pose=None, ids=()):
        """提交一次队列操作，返回 concurrent Future；回执 accepted 只表示队列接受了编辑。

        pose 为 (x, y, z, yaw)，位于配置的 map 坐标系，单位 m 与 rad。服务未就绪、
        提交队列已满或超过 3 s 无应答时 Future 以异常结束。
        """
        result = Future()
        if self.queue_client is None:
            result.set_exception(ValueError("waypoint queue is disabled by profile"))
            return result
        try:
            self.queue_jobs.put_nowait((result, QUEUE_OPERATIONS[operation], waypoint_id, pose, list(ids)))
        except thread_queue.Full:
            result.set_exception(RuntimeError("too many pending queue requests"))
        return result

    def run_queue_jobs(self):
        from plan_interfaces.srv import ManageWaypointQueue

        while True:
            try:
                result, operation, waypoint_id, pose, ids = self.queue_jobs.get_nowait()
            except thread_queue.Empty:
                return
            if result.cancelled():
                continue
            if not self.queue_client.service_is_ready():
                result.set_exception(RuntimeError("waypoint queue service is not available"))
                continue
            request = ManageWaypointQueue.Request()
            request.operation = operation
            request.ids = ids
            if pose is not None:
                x, y, z, yaw = pose
                request.waypoint.id = waypoint_id
                request.waypoint.pose.header.frame_id = self.profile["goals"]["frame"]
                request.waypoint.pose.pose.position.x = x
                request.waypoint.pose.pose.position.y = y
                request.waypoint.pose.pose.position.z = z
                request.waypoint.pose.pose.orientation.z = math.sin(yaw / 2)
                request.waypoint.pose.pose.orientation.w = math.cos(yaw / 2)
            call = self.queue_client.call_async(request)
            call.add_done_callback(lambda done, result=result: self.finish_queue_call(done, result))

    def finish_queue_call(self, call, result):
        try:
            response = call.result()
            state = queue_state_json(response.state)
            with self.queue_lock:
                self.queue_state, self.queue_state_at = state, time.monotonic()
            result.set_result({"accepted": bool(response.accepted), "reason": response.reason, "state": state})
        except Exception as error:  # 服务异常原样转交 HTTP 层报告。
            result.set_exception(error)

    def capabilities(self):
        return []

    def events_after(self, sequence):
        return []

    def publish_goal(self, x, y, z, yaw):
        """使用 ROS 时间发布 map 中的目标；仅返回消息，不推导导航结果。"""
        import math

        if self.goal_pub is None:
            raise ValueError("goal publishing is disabled by profile")
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.profile["goals"]["frame"]
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_pub.publish(msg)
        return message_to_ordereddict(msg)


# 给出累计条数和接收频率；超过 max(2 s, 三个周期) 没有新消息时频率按 0 报告。
def rate_fields(stats, layer_id, now):
    stat = stats.get(layer_id)
    if stat is None:
        return {"rate_hz": 0.0, "count": 0}
    silent = now - stat["last"]
    live = stat["hz"] > 0 and silent < max(2.0, 3.0 / stat["hz"])
    return {"rate_hz": stat["hz"] if live else 0.0, "count": stat["count"]}


class DisplayGateway(Node):
    # 按配置类型订阅每个图层，创建 TF Buffer 和 Marker 缓存，并启动独立的显示转换线程。
    def __init__(self, profile):
        super().__init__("console_display")
        self.profile = profile
        self.lock = threading.Lock()
        # 点云逐条入 FIFO；普通状态取最新值；Marker 保存有界增量。
        self.pending = {}
        budgets = profile["budgets"]
        self.cloud_pending = CloudFrames(
            budgets["max_pending_cloud_frames"], budgets["max_pending_cloud_bytes"]
        )
        self.cloud_history = CloudFrames(
            budgets["max_stream_cloud_frames"], budgets["max_stream_cloud_bytes"]
        )
        self.cloud_ids = {
            layer["id"] for layer in profile["layers"] if layer["type"] in CLOUD_TYPES
        }
        self.listeners = set()
        self.wake = threading.Event()
        self.retries = {}
        self.marker_queues = {}
        self.marker_overflows = set()
        self.marker_stores = {}
        self.marker_transforms = {}
        self.marker_published = {}
        self.marker_received = {}
        self.latest = {}
        self.revisions = {}
        # 每层累计条数与接收间隔滑动平均，用于界面显示 Hz，不参与数据新鲜度判断。
        self.stats = {}
        self.conversion_stats = {}
        # TF 宽限期：等待最新 TF 追上消息时间戳的最长时间，超过后才向页面报告错误。
        self.tf_grace = min(3.0, profile["budgets"]["tf_retry_seconds"])
        self.subscriptions_by_id = {}
        self.subscription_specs = {}
        self.demand_by_owner = {}
        self.active_layers = None
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.stop_event = threading.Event()
        for layer in profile["layers"]:
            msg_type = get_message(layer["type"])
            qos = sensor_qos()
            if layer["type"] in CLOUD_TYPES:
                qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            if layer["type"].startswith("visualization_msgs/msg/Marker"):
                qos = QoSProfile(depth=50)
                self.marker_queues[layer["id"]] = deque()
                self.marker_stores[layer["id"]] = MarkerStore(
                    profile["budgets"]["max_markers"], profile["budgets"]["max_points"]
                )
                self.marker_transforms[layer["id"]] = {}
            if layer.get("durability") == "transient_local":
                # 规划器对同一 Topic 连续发布不同 ns/id 的持久 Marker，晚加入也要保留整组增量。
                depth = 50 if layer["type"].startswith("visualization_msgs/msg/Marker") else 1
                qos = QoSProfile(depth=depth, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            # 默认参数绑定本次迭代的 layer，避免所有回调最终都写进最后一个图层。
            callback = lambda msg, layer=layer: self.receive(layer, msg)
            self.subscription_specs[layer["id"]] = (msg_type, layer["topic"], callback, qos)
            self.subscriptions_by_id[layer["id"]] = self.create_subscription(
                msg_type, layer["topic"], callback, qos
            )

        # HTTP only updates demand under the lock; ROS subscription ownership
        # stays in this node's executor. TF Buffer subscriptions remain live.
        self.demand_timer = self.create_timer(0.05, self.apply_demand)
        # 回调只入队，序列化和 TF 查询交给独立工作线程。
        self.worker = threading.Thread(target=self.convert_loop, daemon=True)
        self.cloud_worker = threading.Thread(target=self.convert_cloud_loop, daemon=True)
        self.worker.start()
        self.cloud_worker.start()

    def enable_demand(self):
        with self.lock:
            self.active_layers = set()

    def set_demand(self, owner, selected):
        with self.lock:
            self.demand_by_owner[owner] = set(selected)
            self.active_layers = set().union(*self.demand_by_owner.values())
        self.wake.set()

    def release_demand(self, owner):
        with self.lock:
            self.demand_by_owner.pop(owner, None)
            self.active_layers = set().union(*self.demand_by_owner.values())
        self.wake.set()

    def apply_demand(self):
        with self.lock:
            selected = None if self.active_layers is None else set(self.active_layers)
        if selected is None:
            return
        for layer_id in set(self.subscriptions_by_id) - selected:
            self.destroy_subscription(self.subscriptions_by_id.pop(layer_id))
        for layer_id in selected - set(self.subscriptions_by_id):
            msg_type, topic, callback, qos = self.subscription_specs[layer_id]
            if layer_id in self.cloud_ids:
                qos = sensor_qos()
            self.subscriptions_by_id[layer_id] = self.create_subscription(msg_type, topic, callback, qos)
        with self.lock:
            self.pending = {key: value for key, value in self.pending.items() if key in selected}
            self.retries = {key: value for key, value in self.retries.items() if key in selected}
            self.cloud_pending.retain(selected)
            for key in set(self.marker_queues) - selected:
                self.marker_queues[key].clear()

    # 点云按原消息时间入有界 FIFO；回调不做转换，不等待网络客户端。
    def receive(self, layer, message):
        received = time.monotonic()
        layer_id = layer["id"]
        with self.lock:
            if self.active_layers is not None and layer_id not in self.active_layers:
                return
            self.update_stats(layer_id, received)
            if layer_id in self.marker_queues:
                markers = message.markers if hasattr(message, "markers") else [message]
                queue = self.marker_queues[layer_id]
                if len(queue) + len(markers) > self.profile["budgets"]["max_marker_updates"]:
                    queue.clear()
                    self.marker_overflows.add(layer_id)
                else:
                    queue.extend((marker, received) for marker in markers)
                self.marker_received[layer_id] = received
            elif layer_id in self.cloud_ids:
                size = (
                    len(message)
                    if isinstance(message, (bytes, bytearray, memoryview))
                    else len(message.points) * 20 if layer["type"] == LIVOX_TYPE else len(message.data)
                )
                if self.active_layers is not None:
                    self.cloud_pending.retain(set(self.active_layers) - {layer_id})
                self.cloud_pending.append(
                    layer_id, (layer, message, received, self.stats[layer_id]["count"]), size + 1024
                )
            else:
                self.pending[layer_id] = (layer, message, received)
                self.retries.pop(layer_id, None)
        self.wake.set()

    # 累计该层消息条数，并以 0.8/0.2 权重更新接收间隔对应的频率；调用方持有 self.lock。
    def update_stats(self, layer_id, received):
        stat = self.stats.setdefault(layer_id, {"count": 0, "last": None, "hz": 0.0})
        if stat["last"] is not None and received > stat["last"]:
            instant = 1.0 / (received - stat["last"])
            stat["hz"] = instant if stat["hz"] == 0.0 else 0.8 * stat["hz"] + 0.2 * instant
        stat["count"] += 1
        stat["last"] = received

    # 返回当前 TF 缓冲中的 frame 列表；静态变换没有更新时间，动态变换给出相对 ROS 时钟的年龄。
    def tf_tree(self):
        frames = yaml.safe_load(self.tf_buffer.all_frames_as_yaml()) or {}
        now = self.get_clock().now().nanoseconds * 1e-9
        result = []
        for frame, info in sorted(frames.items()):
            rate = float(info.get("rate", 0.0))
            latest = float(info.get("most_recent_transform", 0.0))
            static = rate >= 9999.0
            result.append(
                {
                    "frame": frame,
                    "parent": info.get("parent", ""),
                    "broadcaster": info.get("broadcaster", ""),
                    "rate_hz": None if static else rate,
                    "static": static,
                    "age_seconds": None if static or latest <= 0 else max(0.0, now - latest),
                }
            )
        return result

    # 查询消息 frame 到 fixed_frame 的 TF；普通消息用 header.stamp，锁帧 Marker 用最新 TF。
    def transform(self, message, fixed=None, source_frame=None):
        header = getattr(message, "header", None)
        if header is None:
            return None
        fixed = fixed or self.profile["fixed_frame"]
        frame_id = getattr(header, "frame_id", "") or source_frame
        if not frame_id:
            raise ValueError("message frame_id is empty")
        if frame_id == fixed:
            return {
                "translation": {"x": 0, "y": 0, "z": 0},
                "rotation": {"x": 0, "y": 0, "z": 0, "w": 1},
            }
        # 普通数据按 ROS stamp 对齐；frame_locked Marker 查询当前变换。
        at_time = Time() if getattr(message, "frame_locked", False) else Time.from_msg(header.stamp)
        # 信封保存变换而不改写点数据，浏览器稍后按旋转再平移绘制到 fixed_frame。
        transform = self.tf_buffer.lookup_transform(fixed, frame_id, at_time)
        return message_to_ordereddict(transform.transform)

    # 逐项把 TFMessage 中的子坐标系解析到 fixed_frame，成功结果和失败原因分别返回。
    def frame_transforms(self, message, fixed=None):
        resolved, warnings = [], []
        fixed = fixed or self.profile["fixed_frame"]
        for item in message.transforms:
            try:
                if item.header.frame_id == fixed:
                    resolved.append(message_to_ordereddict(item))
                else:
                    transform = self.tf_buffer.lookup_transform(
                        fixed, item.child_frame_id, Time.from_msg(item.header.stamp)
                    )
                    resolved.append(message_to_ordereddict(transform))
            except TransformException as exc:
                warnings.append(item.child_frame_id + ": " + str(exc))
        return resolved, warnings

    # TF Display 按指定帧查询最新缓存，包含 /tf_static 中的帧，普通传感器仍按消息时间查询。
    def selected_frame_transforms(self, frames, fixed, include_parent=True):
        # 独立 Axes 不画父子箭头，无需导出和解析整棵 TF YAML 树。
        tree = {entry["frame"]: entry for entry in self.tf_tree()} if include_parent else {}
        resolved, warnings = [], []
        for frame in frames:
            try:
                if frame == fixed:
                    resolved.append(
                        {
                            "header": {"frame_id": fixed, "stamp": {"sec": 0, "nanosec": 0}},
                            "child_frame_id": fixed,
                            "transform": self.identity(),
                            "age_seconds": None,
                        }
                    )
                    continue
                transform = self.tf_buffer.lookup_transform(fixed, frame, Time())
                item = message_to_ordereddict(transform)
                metadata = tree.get(frame, {})
                # 返回的 stamp 是 fixed 到 frame 整条链的公共时间，静态子边也继承动态祖先年龄。
                stamp_ns = Time.from_msg(transform.header.stamp).nanoseconds
                item["age_seconds"] = (
                    max(0.0, (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9)
                    if stamp_ns
                    else None
                )
                parent = metadata.get("parent")
                if parent:
                    item["source_transform"] = message_to_ordereddict(
                        self.tf_buffer.lookup_transform(parent, frame, Time())
                    )
                resolved.append(item)
            except TransformException as exc:
                warnings.append(frame + ": " + str(exc))
        return resolved, warnings

    # 创建含图层身份、原接收时刻和错误占位的显示信封，后续转换填入消息与变换。
    def envelope(self, layer, received):
        return {
            "kind": "display",
            "layer_id": layer["id"],
            "topic": layer["topic"],
            "type": layer["type"],
            "frame": layer.get("fixed_frame", self.profile["fixed_frame"]),
            "received_at": received,
            "error": None,
            "transform": None,
        }

    # 点云同时写入发送历史；通知只唤醒客户端事件循环，ROS 线程不执行网络发送。
    def store_envelope(self, layer, envelope):
        with self.lock:
            if self.active_layers is not None and layer["id"] not in self.active_layers:
                return
            received = time.monotonic()
            stat = self.conversion_stats.setdefault(
                layer["id"], {"count": 0, "last": None, "hz": 0.0}
            )
            if stat["last"] is not None and received > stat["last"]:
                instant = 1.0 / (received - stat["last"])
                stat["hz"] = instant if not stat["hz"] else 0.8 * stat["hz"] + 0.2 * instant
            stat["last"], stat["count"] = received, stat["count"] + 1
            revision = self.revisions.get(layer["id"], 0) + 1
            self.revisions[layer["id"]] = revision
            envelope["revision"] = revision
            envelope["converted_at"] = received
            self.latest[layer["id"]] = envelope
            if layer["id"] in self.cloud_ids:
                data = (envelope.get("message") or {}).get("data", "")
                self.cloud_history.append(layer["id"], envelope, len(data) + 2048)
            listeners = list(self.listeners)
        for notify in listeners:
            notify()

    def add_listener(self, notify):
        with self.lock:
            self.listeners.add(notify)

    def remove_listener(self, notify):
        with self.lock:
            self.listeners.discard(notify)

    # 构造零平移、单位四元数，表示数据已经处于固定坐标系。
    @staticmethod
    def identity():
        return {
            "translation": {"x": 0, "y": 0, "z": 0},
            "rotation": {"x": 0, "y": 0, "z": 0, "w": 1},
        }

    # 序列化普通消息并附加源 frame 到 fixed_frame 的变换；缺 TF 时保存原消息等待重试。
    def convert_regular(self, layer, message, received, source_sequence=None):
        started = time.monotonic()
        envelope = self.envelope(layer, received)
        # 显示家族在成功与错误路径保持一致，浏览器才能按同一队列保留有效扫描。
        if layer["type"] == LIVOX_TYPE:
            envelope["source_type"] = LIVOX_TYPE
            envelope["type"] = "sensor_msgs/msg/PointCloud2"
        elif layer["type"] == SDF_TYPE:
            envelope["source_type"] = SDF_TYPE
            envelope["type"] = "nav_msgs/msg/OccupancyGrid"
        if source_sequence is not None:
            envelope["source_sequence"] = source_sequence
        source_frame = layer.get("source_frame") if layer["type"] == LIVOX_TYPE else None
        fixed = layer.get("fixed_frame", self.profile["fixed_frame"])
        envelope["frame"] = getattr(
            getattr(message, "header", None), "frame_id", source_frame or ""
        )
        try:
            envelope["message"], envelope["sampled_points"] = display_json(
                message,
                layer["type"],
                self.profile["budgets"],
                source_frame,
                binary=layer["type"] in CLOUD_TYPES,
            )
            transform_source = message
            if layer["type"] == LIVOX_TYPE and isinstance(message, (bytes, bytearray, memoryview)):
                # 只构造标准 header 供现有 TF 查询，点数组保持 CDR 字节，不做对象反序列化。
                transform_source = PoseStamped()
                header = envelope["message"]["header"]
                transform_source.header.frame_id = header["frame_id"]
                transform_source.header.stamp.sec = header["stamp"]["sec"]
                transform_source.header.stamp.nanosec = header["stamp"]["nanosec"]
            # String 状态没有 Header 或空间坐标；页面状态面板直接读取其数据。
            if layer["type"] != "std_msgs/msg/String":
                envelope["transform"] = self.transform(transform_source, fixed, source_frame)
            if layer["type"] == "tf2_msgs/msg/TFMessage":
                envelope["frame"] = fixed
                envelope["transform"] = self.identity()
                selected = layer.get("style", {}).get("tf_frames", [])
                if selected:
                    style = layer.get("style", {})
                    include_parent = style.get("tf_display_mode", "tf") == "tf" and style.get(
                        "tf_arrows", True
                    )
                    result = self.selected_frame_transforms(selected, fixed, include_parent)
                else:
                    result = self.frame_transforms(message, fixed)
                envelope["frame_transforms"], envelope["warnings"] = result
            stamp = getattr(getattr(transform_source, "header", None), "stamp", None)
            if stamp is not None:
                envelope["source_stamp_age_seconds"] = (
                    self.get_clock().now().nanoseconds - Time.from_msg(stamp).nanoseconds
                ) * 1e-9
        except (ValueError, TransformException, OverflowError) as exc:
            # 消息时间戳可能比最新 TF 新几十毫秒，先在宽限期内按显示周期重试，不向页面报错。
            if isinstance(exc, TransformException) and time.monotonic() - received < self.tf_grace:
                if layer["id"] in self.cloud_ids:
                    return False
                with self.lock:
                    self.retries[layer["id"]] = (time.monotonic(), layer, message, received)
                return
            reason = (
                f"{envelope['frame']} -> {fixed}: {exc}"
                if isinstance(exc, TransformException)
                else str(exc)
            )
            envelope["error"], envelope["message"] = reason, None
            # TF 迟到时保留原接收时间，有界重试也不改变数据年龄。
            if isinstance(exc, TransformException) and layer["id"] not in self.cloud_ids:
                with self.lock:
                    self.retries[layer["id"]] = (
                        time.monotonic() + self.profile["budgets"]["tf_retry_seconds"],
                        layer,
                        message,
                        received,
                    )
        envelope["queue_seconds"] = started - received
        envelope["conversion_seconds"] = time.monotonic() - started
        self.store_envelope(layer, envelope)
        return True

    # 合并队列增量并删除过期对象，为存活 Marker 计算 TF 和剩余寿命，再发布全量快照。
    def convert_markers(self, layer, now):
        layer_id = layer["id"]
        store = self.marker_stores[layer_id]
        with self.lock:
            queue = list(self.marker_queues[layer_id])
            self.marker_queues[layer_id].clear()
            overflow = layer_id in self.marker_overflows
            self.marker_overflows.discard(layer_id)
        if overflow:
            store.overflow()
        for marker, received in queue:
            store.apply(marker, received)

        # 先合并增量并结算寿命，再生成前端可直接替换的全量快照。
        store.expire(now)
        last_revision, next_retry = self.marker_published.get(layer_id, (-1, 0.0))
        locked = any(
            getattr(entry.message, "frame_locked", False) for entry in store.entries.values()
        )
        if last_revision == store.revision and not locked and now < next_retry:
            return
        if not queue and layer_id not in self.marker_received:
            return
        envelope = self.envelope(layer, self.marker_received.get(layer_id, now))
        envelope.update(
            type="visualization_msgs/msg/MarkerArray",
            source_type=layer["type"],
            transform=self.identity(),
        )
        try:
            if store.error:
                raise ValueError(store.error)
            messages, transforms, remaining = [], [], []
            cache = self.marker_transforms[layer_id]
            for key in list(cache):
                if key not in store.entries:
                    del cache[key]
            for key, entry in store.entries.items():
                message = message_to_ordereddict(entry.message)
                # generation 标识 Marker 更新；锁帧对象每次重新查询 TF。
                cached = cache.get(key)
                if cached is None or cached[0] != entry.generation or entry.message.frame_locked:
                    cached = (
                        entry.generation,
                        self.transform(entry.message, layer.get("fixed_frame")),
                    )
                    cache[key] = cached
                # 剩余寿命仍以原始单调接收期限为准。
                left = max(0.0, entry.expires_at - now)
                if left != float("inf"):
                    message["lifetime"] = {"sec": int(left), "nanosec": int(left % 1 * 1e9)}
                # 三个数组保持相同索引，前端可将每个 Marker 与其 TF、剩余寿命一一配对。
                messages.append(message)
                transforms.append(cached[1])
                remaining.append(None if left == float("inf") else left)
            if (
                len(json.dumps(messages, allow_nan=False).encode("utf-8"))
                > self.profile["budgets"]["max_message_bytes"]
            ):
                raise ValueError("marker snapshot exceeds byte budget")
            envelope.update(
                message={"markers": messages},
                transforms=transforms,
                marker_lifetime_remaining_seconds=remaining,
                snapshot=True,
            )
            self.marker_published[layer_id] = (store.revision, float("inf"))
        except (ValueError, TransformException, OverflowError) as exc:
            # 与普通消息相同，TF 宽限期内按显示周期重试，期间页面继续保留上一份快照。
            if (
                isinstance(exc, TransformException)
                and now - envelope["received_at"] < self.tf_grace
            ):
                self.marker_published[layer_id] = (
                    store.revision,
                    now + 1.0 / self.profile["budgets"]["display_hz"],
                )
                return
            envelope.update(error=str(exc), message=None)
            self.marker_published[layer_id] = (
                store.revision,
                now + self.profile["budgets"]["tf_retry_seconds"],
            )
        self.store_envelope(layer, envelope)

    # 点云单独工作，其他状态的大消息转换不占用点云 FIFO 的工作线程。
    def convert_cloud_loop(self):
        tf_waiting = set()
        while not self.stop_event.is_set():
            with self.lock:
                self.wake.clear()
                clouds = self.cloud_pending.take()
            if self.active_layers is not None:
                weights = {"map": 8, "processed": 3, "raw": 1}
                clouds.sort(key=lambda item: -weights.get(item[1][0].get("view"), 1))
            blocked, waiting = set(), []
            for item in clouds:
                layer_id, value, _ = item
                layer, _, received, source_sequence = value
                continuous = layer.get("style", {}).get("decay_seconds", 1.5) > 0
                # 等待 TF 的帧必须完成重试或报告缺口，不能在宽限期边界被当作普通积压静默丢弃。
                if (
                    continuous
                    and (layer_id, source_sequence) not in tf_waiting
                    and time.monotonic() - received
                    > self.profile["budgets"]["max_cloud_queue_seconds"]
                ):
                    with self.lock:
                        self.cloud_pending.dropped[layer_id] = (
                            self.cloud_pending.dropped.get(layer_id, 0) + 1
                        )
                    continue
                if layer_id in blocked or not self.convert_regular(*value):
                    blocked.add(layer_id)
                    waiting.append(item)
            tf_waiting = {(layer_id, value[3]) for layer_id, value, _ in waiting}
            with self.lock:
                if self.active_layers is not None:
                    newest = {layer_id for layer_id, _, _ in self.cloud_pending.frames}
                    waiting = [item for item in waiting
                               if item[0] in self.active_layers and item[0] not in newest]
                self.cloud_pending.prepend(waiting)
            self.wake.wait(0.01 if waiting else None)

    # 非点云状态及 Marker 按显示调度更新，原有 TF 重试保留接收时间。
    def convert_loop(self):
        marker_layers = [
            layer for layer in self.profile["layers"] if layer["id"] in self.marker_stores
        ]
        period = 1.0 / self.profile["budgets"]["display_hz"]
        deadline = time.monotonic()
        while not self.stop_event.is_set():
            deadline += period
            now = time.monotonic()
            with self.lock:
                pending, self.pending = self.pending, {}
                for key, retry in list(self.retries.items()):
                    if retry[0] <= now:
                        pending.setdefault(key, retry[1:])
                        del self.retries[key]
            for layer, message, received in pending.values():
                self.convert_regular(layer, message, received)
            for layer in marker_layers:
                with self.lock:
                    active = self.active_layers is None or layer["id"] in self.active_layers
                if active:
                    self.convert_markers(layer, now)
            delay = deadline - time.monotonic()
            if delay <= 0:
                deadline = time.monotonic()
            elif self.stop_event.wait(delay):
                break

    # 复制所有最新信封并以当前单调时刻计算接收年龄；读取缓存不改变样本的时间基准。
    def displays(self, revisions=None):
        now = time.monotonic()
        with self.lock:
            envelopes = list(self.latest.values())
            if revisions is not None:
                envelopes = [
                    envelope
                    for envelope in envelopes
                    if envelope["layer_id"] not in self.cloud_ids
                    or envelope["layer_id"] not in revisions
                ]
                envelopes.extend(
                    envelope
                    for layer_id, envelope, _ in self.cloud_history.frames
                    if layer_id in revisions and envelope["revision"] > revisions[layer_id]
                )
            # 重连或 TF 重试保留原样本年龄，发送缓存不会制造新数据。
            return [
                {
                    **envelope,
                    "age_seconds": max(0.0, now - envelope["received_at"]),
                    **rate_fields(self.stats, envelope["layer_id"], now),
                    "conversion_rate_hz": rate_fields(
                        self.conversion_stats, envelope["layer_id"], now
                    )["rate_hz"],
                    "converted_count": self.conversion_stats.get(envelope["layer_id"], {}).get(
                        "count", 0
                    ),
                    "pending_dropped_frames": (
                        getattr(self, "cloud_pending", None).dropped.get(envelope["layer_id"], 0)
                        if hasattr(self, "cloud_pending")
                        else 0
                    ),
                }
                for envelope in envelopes
            ]

    # 唤醒转换线程退出，并最多等待 2 s，供服务关闭时释放节点资源。
    def close(self):
        self.stop_event.set()
        self.wake.set()
        self.worker.join(timeout=2)
        self.cloud_worker.join(timeout=2)
