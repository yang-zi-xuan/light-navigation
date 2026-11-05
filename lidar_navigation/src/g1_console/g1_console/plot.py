# 曲线数据网关：按页面持有只读订阅，把消息展平为数值字段并保存有界环形缓冲。
"""Read-only plot data path. Subscriptions are bounded, shared per topic and held per page."""

from collections import deque
from concurrent.futures import Future
import math
import numbers
import queue
import re
import threading
import time

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

# 点云、图像、地图和 Marker 通过图层显示，不进入曲线展平。
DENIED_TYPES = (
    "livox_ros_driver2/msg/CustomMsg",
    "sensor_msgs/msg/PointCloud2",
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/CompressedImage",
    "nav_msgs/msg/OccupancyGrid",
    "visualization_msgs/msg/",
)
MAX_ARRAY = 16  # 超过该长度的数组整体跳过，避免协方差和原始字节进入字段树。
MAX_DEPTH = 6  # 嵌套消息的展平深度上限。
TOPIC_PATTERN = re.compile(r"/[A-Za-z0-9_]+(/[A-Za-z0-9_]+)*")
CHUNK_SAMPLES = 400  # 每个页面每个周期每个话题最多发送的样本数。


# 单位四元数转 ZYX 欧拉角；模长非有限或接近零时不派生，避免输出无意义角度。
def quaternion_to_rpy(q):
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm < 1e-6:
        return {}
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    return {
        "roll": math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)),
        "pitch": math.asin(sin_pitch),
        "yaw": math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)),
    }


# 把消息递归展平成 {字段路径: 浮点值}；返回字段字典和是否因字段数上限被截断。
def flatten_numeric(message, max_fields=256, max_array=MAX_ARRAY):
    fields = {}
    truncated = False

    # 写入一个字段；达到上限后丢弃并记录截断。
    def put(path, value):
        nonlocal truncated
        if len(fields) >= max_fields:
            truncated = True
            return
        fields[path] = value

    # 对象字段用点号连接，数组元素用 [i] 或 [名称]。
    def join(path, name):
        return path + "." + name if path else name

    # 遍历一个值：数值入表，字符串与字节跳过，消息和数组递归。
    def walk(path, value, depth):
        if depth > MAX_DEPTH:
            return
        if isinstance(value, bool):
            put(path, 1.0 if value else 0.0)
        elif isinstance(value, numbers.Real):
            number = float(value)
            if math.isfinite(number):
                put(path, number)
        elif isinstance(value, (str, bytes, bytearray)):
            return
        elif hasattr(value, "get_fields_and_field_types"):
            names = list(value.get_fields_and_field_types())
            # Time 与 Duration 合并为秒，便于直接绘制时间戳和延迟。
            if names == ["sec", "nanosec"]:
                put(path, float(value.sec) + float(value.nanosec) * 1e-9)
                return
            # 四元数除原始分量外，派生按 ZYX 顺序的 roll、pitch、yaw，单位 rad。
            if names == ["x", "y", "z", "w"]:
                for suffix, angle in quaternion_to_rpy(value).items():
                    put(join(path, suffix), angle)
            labels = value.name if isinstance(getattr(value, "name", None), list) else None
            for name in names:
                child = getattr(value, name)
                child_labels = labels if name != "name" else None
                walk_child(join(path, name), child, depth + 1, child_labels)
        elif hasattr(value, "__len__"):
            walk_sequence(path, value, depth, None)

    # 数组分支；与 name 数组等长时，用名称标注元素，例如 JointState 的 position[FL_hip]。
    def walk_child(path, child, depth, labels):
        if hasattr(child, "__len__") and not isinstance(child, (str, bytes, bytearray)):
            walk_sequence(path, child, depth, labels)
        else:
            walk(path, child, depth)

    def walk_sequence(path, sequence, depth, labels):
        if len(sequence) > max_array or depth > MAX_DEPTH:
            return
        use_names = labels is not None and len(labels) == len(sequence)
        for index, item in enumerate(sequence):
            key = labels[index] if use_names and labels[index] else index
            walk(path + "[" + str(key) + "]", item, depth + 1)

    walk("", message, 0)
    return fields, truncated


# 判断类型是否进入大消息拒绝列表。
def is_denied(type_name):
    return any(type_name.startswith(prefix) for prefix in DENIED_TYPES)


class PlotTopic:
    # 保存一个话题的订阅、字段顺序、环形缓冲、持有页面和接收统计。
    def __init__(self, topic, type_name, uid, buffer_size):
        self.topic, self.type_name, self.uid = topic, type_name, uid
        self.subscription = None
        self.fields = []
        self.truncated = False
        self.buffer = deque(maxlen=buffer_size)
        self.next_index = 0
        self.holders = set()
        self.count = 0
        self.hz = 0.0
        self.last_received = None
        self.last_accepted = 0.0


class PlotGateway(Node):
    # 创建请求队列与处理定时器；订阅的创建和销毁都在显示 executor 线程中执行。
    def __init__(self, profile):
        super().__init__("console_plot")
        budgets = profile["budgets"]
        self.max_topics = budgets["max_plot_topics"]
        self.max_hz = budgets["plot_max_hz"]
        self.history_seconds = budgets["plot_history_seconds"]
        self.max_fields = budgets["plot_max_fields"]
        self.lock = threading.Lock()
        self.topics = {}
        self.requests = queue.Queue()
        self.uid = 0
        self.create_timer(0.05, self.process_requests)

    # HTTP 线程提交订阅请求，返回的 Future 在 executor 线程处理后给出话题信息或错误。
    def subscribe(self, topic, page_id):
        return self.enqueue("subscribe", topic, page_id)

    # HTTP 线程提交取消持有请求。
    def unsubscribe(self, topic, page_id):
        return self.enqueue("unsubscribe", topic, page_id)

    # WS 断开时释放该页面持有的全部话题，不需要结果。
    def release(self, page_id):
        self.enqueue("release", "", page_id)

    # 把一次操作放入线程安全队列，结果通过 Future 返回。
    def enqueue(self, operation, topic, page_id):
        future = Future()
        self.requests.put((operation, topic, page_id, future))
        return future

    # 在 executor 线程中排空请求队列，把每个异常写回对应 Future。
    def process_requests(self):
        while True:
            try:
                operation, topic, page_id, future = self.requests.get_nowait()
            except queue.Empty:
                return
            # Claim execution before changing holders. A cancelled queued
            # request has no effects; once running, cancellation cannot race
            # set_result and escape into the ROS executor's spin loop.
            if not future.set_running_or_notify_cancel():
                continue
            try:
                if operation == "subscribe":
                    result = self.add_holder(topic, page_id)
                elif operation == "unsubscribe":
                    self.drop_holder(topic, page_id)
                    result = {"topic": topic}
                else:
                    for name in list(self.topics):
                        self.drop_holder(name, page_id)
                    result = {}
                future.set_result(result)
            except ValueError as exc:
                future.set_exception(exc)

    # 检查话题名、图中存在性、类型和数量限额，必要时创建共享订阅，并记录页面持有。
    def add_holder(self, topic, page_id):
        if not TOPIC_PATTERN.fullmatch(topic) or len(topic) > 256:
            raise ValueError("topic must be an absolute ROS topic name")
        entry = self.topics.get(topic)
        if entry is None:
            if len(self.topics) >= self.max_topics:
                raise ValueError("plot topic limit reached: " + str(self.max_topics))
            types = dict(self.get_topic_names_and_types()).get(topic)
            if not types:
                raise ValueError("topic is not present in the ROS graph")
            allowed = [name for name in types if not is_denied(name)]
            if not allowed:
                raise ValueError("this message type is shown through layers, not plots")
            try:
                message_type = get_message(allowed[0])
            except (ModuleNotFoundError, AttributeError, ValueError) as exc:
                raise ValueError("message type cannot be loaded: " + allowed[0]) from exc
            self.uid += 1
            entry = PlotTopic(topic, allowed[0], self.uid, int(self.history_seconds * self.max_hz))
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            entry.subscription = self.create_subscription(
                message_type, topic, lambda msg, entry=entry: self.on_message(entry, msg), qos
            )
            with self.lock:
                self.topics[topic] = entry
        with self.lock:
            entry.holders.add(page_id)
            return self.describe(entry)

    # 页面释放话题；最后一个持有者离开时销毁订阅并丢弃缓冲。
    def drop_holder(self, topic, page_id):
        entry = self.topics.get(topic)
        if entry is None:
            return
        with self.lock:
            entry.holders.discard(page_id)
            if entry.holders:
                return
            del self.topics[topic]
        self.destroy_subscription(entry.subscription)

    # 回调先按 plot_max_hz 丢弃过密消息再展平，保证展平耗时随配置频率有界。
    def on_message(self, entry, message):
        now = time.monotonic()
        with self.lock:
            if entry.last_received is not None and now > entry.last_received:
                instant = 1.0 / (now - entry.last_received)
                entry.hz = instant if entry.hz == 0.0 else 0.8 * entry.hz + 0.2 * instant
            entry.last_received = now
            entry.count += 1
            if now - entry.last_accepted < 1.0 / self.max_hz:
                return
            entry.last_accepted = now
        values, truncated = flatten_numeric(message, self.max_fields)
        stamp = time.time()
        with self.lock:
            # 新字段按首次出现顺序追加，已有字段位置保持稳定。
            known = set(entry.fields)
            entry.fields.extend(path for path in values if path not in known)
            entry.truncated = entry.truncated or truncated
            entry.buffer.append((entry.next_index, stamp, values))
            entry.next_index += 1

    # 描述一个话题的订阅状态；调用方持有锁。
    def describe(self, entry):
        silent = None if entry.last_received is None else time.monotonic() - entry.last_received
        live = entry.hz > 0 and silent is not None and silent < max(2.0, 3.0 / entry.hz)
        return {
            "topic": entry.topic,
            "type": entry.type_name,
            "fields": list(entry.fields),
            "truncated": entry.truncated,
            "rate_hz": entry.hz if live else 0.0,
            "count": entry.count,
            "age_seconds": silent,
        }

    # 返回页面持有话题的状态和全局限额，供曲线页恢复订阅列表。
    def info(self, page_id):
        with self.lock:
            held = [
                self.describe(entry) for entry in self.topics.values() if page_id in entry.holders
            ]
        return {
            "topics": held,
            "limits": {
                "max_topics": self.max_topics,
                "max_hz": self.max_hz,
                "history_seconds": self.history_seconds,
                "max_fields": self.max_fields,
            },
        }

    # 取出该页面每个持有话题游标之后的新样本，并更新游标；字段数变化时附带完整字段表。
    def drain(self, page_id, cursors):
        batches = []
        with self.lock:
            for entry in self.topics.values():
                if page_id not in entry.holders:
                    continue
                uid, last, fields_sent = cursors.get(entry.topic, (entry.uid, -1, 0))
                if uid != entry.uid:
                    last, fields_sent = -1, 0
                fresh = [item for item in entry.buffer if item[0] > last][:CHUNK_SAMPLES]
                if not fresh and fields_sent == len(entry.fields):
                    cursors[entry.topic] = (entry.uid, last, fields_sent)
                    continue
                batch = {
                    "kind": "plot",
                    "topic": entry.topic,
                    "samples": [[stamp, values] for _, stamp, values in fresh],
                }
                if fields_sent != len(entry.fields):
                    batch["fields"] = list(entry.fields)
                batches.append(batch)
                cursors[entry.topic] = (
                    entry.uid,
                    fresh[-1][0] if fresh else last,
                    len(entry.fields),
                )
            # 话题已被销毁的游标一并清除。
            for topic in [name for name in cursors if name not in self.topics]:
                del cursors[topic]
        return batches
