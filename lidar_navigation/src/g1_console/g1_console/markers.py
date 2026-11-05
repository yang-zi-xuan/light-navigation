# Marker 增量状态：合并、删除、预算和单调寿命。
"""Bounded incremental Marker state, independent of browser refresh rate."""

from dataclasses import dataclass
import math


@dataclass
class Entry:
    message: object
    expires_at: float
    generation: int


class MarkerStore:
    # 建立以 (ns, id) 为键的 Marker 缓存，同时累计全层点数和修订号。
    def __init__(self, max_markers, max_points=50000):
        self.max_markers = max_markers
        self.max_points = max_points
        self.point_count = 0
        self.entries = {}
        self.error = None
        self.revision = 0

    # 锁存增量队列溢出错误并推进修订号，使浏览器收到错误而非不完整的正常快照。
    def overflow(self):
        self.error = "marker update queue overflow; await DELETEALL or restart"
        self.revision += 1

    # 按 ADD、DELETE 或 DELETEALL 更新缓存，检查对象和几何预算，并从接收时刻设置寿命。
    def apply(self, marker, received_at):
        # ns/id 决定覆盖与删除对象，DELETEALL 无需有效 pose 或 frame。
        key = (marker.ns, marker.id)
        if marker.action == 3:  # DELETEALL 同时清除预算错误并恢复增量接收。
            self.entries.clear()
            self.point_count = 0
            self.error = None
        elif self.error:
            return
        elif marker.action == 2:
            old = self.entries.pop(key, None)
            if old:
                self.point_count -= len(old.message.points)
        elif marker.action == 0:
            if key not in self.entries and len(self.entries) >= self.max_markers:
                self.error = "marker count budget exceeded; await DELETEALL or restart"
                self.revision += 1
                return
            # 替换对象先扣除旧点数，预算按整个图层累计。
            old = self.entries.get(key)
            point_count = (
                self.point_count + len(marker.points) - (len(old.message.points) if old else 0)
            )
            if (
                point_count > self.max_points
                or len(marker.colors) > self.max_points
                or len(marker.text.encode("utf-8")) > 4096
                or len(marker.mesh_resource.encode("utf-8")) > 4096
            ):
                self.error = "marker geometry/text budget exceeded; await DELETEALL or restart"
                self.revision += 1
                return
            self.point_count = point_count
            # lifetime 从原始接收时刻计时，重发快照不延长寿命。
            lifetime = marker.lifetime.sec + marker.lifetime.nanosec * 1e-9
            # generation 随此对象的更新改变，显示线程据此刷新该对象缓存的 TF。
            self.entries[key] = Entry(
                marker, received_at + lifetime if lifetime > 0 else math.inf, self.revision + 1
            )
        else:
            return
        self.revision += 1

    # 移除 expires_at 已到期的对象并扣减点数；存在删除时推进修订号并返回 True。
    def expire(self, now):
        expired = [key for key, entry in self.entries.items() if entry.expires_at <= now]
        for key in expired:
            self.point_count -= len(self.entries[key].message.points)
            del self.entries[key]
        if expired:
            self.revision += 1
        return bool(expired)
