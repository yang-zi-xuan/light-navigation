"""跟踪浏览器已消费的显示序号，约束应用层积压而非只检查 TCP 写入。"""

from collections import deque


# 固定的只读图层选择仅作用于本连接，不能选择当前视图之外的数据。
def display_selection(message, allowed):
    if not isinstance(message, dict) or set(message) != {"kind", "layer_ids"}:
        raise ValueError("invalid display layer selection")
    layers = message["layer_ids"]
    if (
        message["kind"] != "display_layers"
        or not isinstance(layers, list)
        or len(layers) > len(allowed)
        or any(not isinstance(layer, str) for layer in layers)
        or len(set(layers)) != len(layers)
        or not set(layers) <= allowed
    ):
        raise ValueError("display layers must belong to the current view")
    return set(layers)


# 按图层轮转分配发送窗口，防止持续更新的位姿等图层占满窗口、饿死点云。
def fair_displays(displays, selected, after=None):
    groups = {}
    for display in displays:
        if display["layer_id"] in selected:
            groups.setdefault(display["layer_id"], deque()).append(display)
    layers = list(groups)
    if after in layers:
        index = layers.index(after) + 1
        layers = layers[index:] + layers[:index]
    while layers:
        for layer in layers:
            yield groups[layer].popleft()
        layers = [layer for layer in layers if groups[layer]]


class DisplayFlow:
    def __init__(self, max_pending, timeout):
        self.max_pending, self.timeout = max_pending, timeout
        self.sequence = 0
        self.pending = deque()
        self.acknowledged = 0

    def sent(self, now):
        self.sequence += 1
        self.pending.append((self.sequence, now))
        return self.sequence

    # 仅确认本连接已经发送的有限整数序号，不接受任何 ROS 命令或其他消息。
    def acknowledge(self, message):
        if not isinstance(message, dict) or set(message) != {"kind", "sequence"}:
            raise ValueError("only display_ack is accepted")
        sequence = message["sequence"]
        if (
            message["kind"] != "display_ack"
            or isinstance(sequence, bool)
            or not isinstance(sequence, int)
            or not self.acknowledged <= sequence <= self.sequence
        ):
            raise ValueError("invalid display acknowledgement")
        self.acknowledged = sequence
        while self.pending and self.pending[0][0] <= sequence:
            self.pending.popleft()

    @property
    def full(self):
        return len(self.pending) >= self.max_pending

    def expired(self, now):
        return bool(self.pending and now - self.pending[0][1] > self.timeout)


class StreamShares:
    """Share one gateway wire budget across currently visible clients.

    Map, processed and raw weights are 8:3:1. Removing a demand immediately
    returns its share; token buckets account for complete encoded packets.
    """

    WEIGHTS = {"map": 8, "processed": 3, "raw": 1}

    def __init__(self, maximum):
        self.maximum = maximum
        self.clients = {}

    def select(self, owner, views, now):
        weight = max((self.WEIGHTS.get(view, 1) for view in views), default=0)
        previous = self.clients.get(owner)
        if not weight:
            self.clients.pop(owner, None)
        elif previous is None or previous["weight"] != weight:
            self.clients[owner] = {"weight": weight, "tokens": 0.0, "at": now}

    def rate(self, owner):
        entry = self.clients.get(owner)
        return (self.maximum * entry["weight"] / sum(v["weight"] for v in self.clients.values())
                if entry else 0.0)

    def delay(self, owner, size, now):
        entry = self.clients.get(owner)
        if entry is None:
            return None
        rate = self.rate(owner)
        # A bucket holds one packet; idle clients cannot bank a long burst.
        entry["tokens"] = min(max(size, rate * 0.05),
                              entry["tokens"] + max(0.0, now - entry["at"]) * rate)
        entry["at"] = now
        if entry["tokens"] >= size:
            entry["tokens"] -= size
            return 0.0
        return (size - entry["tokens"]) / rate


def priority_displays(displays, selected, layers, after=None, latest=False):
    """Map geometry precedes clouds; live demand sends the latest sample."""
    items = list(displays)
    if latest:
        current = {}
        for item in items:
            key = item["layer_id"]
            if key not in current or item["revision"] > current[key]["revision"]:
                current[key] = item
        items = list(current.values())
    ordered = list(fair_displays(items, selected, after))
    weights = StreamShares.WEIGHTS
    return sorted(ordered, key=lambda item: -weights.get(layers.get(item["layer_id"], {}).get("view"), 1))
