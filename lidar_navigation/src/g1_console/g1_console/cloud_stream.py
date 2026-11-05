"""点云逐帧缓存，调用方持有网关锁；按帧数及数据字节预算淘汰最旧帧。"""

from collections import deque


class CloudFrames:
    def __init__(self, max_frames, max_bytes):
        self.max_frames, self.max_bytes = max_frames, max_bytes
        self.frames = deque()
        self.bytes = 0
        self.dropped = {}

    # size 包括数据及固定元数据开销；每项保存所属图层，便于归属溢出计数。
    def append(self, layer_id, value, size):
        self.frames.append((layer_id, value, size))
        self.bytes += size
        self.trim()

    def trim(self):
        while len(self.frames) > self.max_frames or self.bytes > self.max_bytes:
            layer_id, _, size = self.frames.popleft()
            self.bytes -= size
            self.dropped[layer_id] = self.dropped.get(layer_id, 0) + 1

    # 工作线程一次取走有界批次，后续回调可以继续写入。
    def take(self):
        frames = list(self.frames)
        self.frames.clear()
        self.bytes = 0
        return frames

    # TF 未到的帧放回新消息之前，保持同层原接收顺序及统一预算。
    def prepend(self, frames):
        self.frames.extendleft(reversed(frames))
        self.bytes += sum(size for _, _, size in frames)
        self.trim()


    def retain(self, selected):
        """Drop hidden or superseded pending clouds before conversion."""
        kept = deque()
        for item in self.frames:
            layer_id, _, size = item
            if layer_id in selected:
                kept.append(item)
            else:
                self.bytes -= size
                self.dropped[layer_id] = self.dropped.get(layer_id, 0) + 1
        self.frames = kept
