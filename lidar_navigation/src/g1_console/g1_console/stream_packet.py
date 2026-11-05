"""单帧 JSON/BPXC 与有界 BPXB 批次，保留原消息字节及各帧元数据。"""

import json
import struct


def encode_display(envelope):
    message = envelope.get("message") or {}
    data = message.get("data")
    if not isinstance(data, bytes):
        return json.dumps(envelope, separators=(",", ":"), allow_nan=False)
    metadata = {
        **envelope,
        "message": {key: value for key, value in message.items() if key != "data"},
    }
    header = json.dumps(metadata, separators=(",", ":"), allow_nan=False).encode("utf-8")
    return b"BPXC" + struct.pack("<I", len(header)) + header + data


class DisplayBatch:
    """逐候选计量完整包，入批前约束元数据及主体，避免组装超大 JSON。"""

    PREFIX = b'{"kind":"display_batch","displays":['
    SUFFIX = b"]}"

    def __init__(self, sequence, max_bytes):
        self.sequence, self.max_bytes = sequence, max_bytes
        self.headers, self.bodies = [], []
        self.header_bytes = 0
        self.point_bytes = 0
        self.single = None

    def __len__(self):
        return len(self.headers)

    # 失败不改变当前批次，调用方可先发送已有部分，再在下一批重试候选。
    def append(self, envelope):
        message = envelope.get("message") or {}
        data = message.get("data")
        item = {**envelope, "stream_sequence": self.sequence}
        body = data if isinstance(data, bytes) else b""
        if isinstance(data, bytes):
            item["message"] = {key: value for key, value in message.items() if key != "data"}
            item.update(data_offset=self.point_bytes, data_length=len(data))
        header = json.dumps(item, separators=(",", ":"), allow_nan=False).encode("utf-8")
        single = None
        if not self.headers:
            single = encode_display({**envelope, "stream_sequence": self.sequence})
            size = len(single.encode("utf-8")) if isinstance(single, str) else len(single)
        else:
            size = (
                8
                + len(self.PREFIX)
                + self.header_bytes
                + len(header)
                + len(self.headers)
                + len(self.SUFFIX)
                + self.point_bytes
                + len(body)
            )
        if size > self.max_bytes:
            return False
        self.headers.append(header)
        self.bodies.append(body)
        self.header_bytes += len(header)
        self.point_bytes += len(body)
        if single is not None:
            self.single = single
        return True

    # 单帧保留原文本或 BPXC 格式，多帧共享 ACK 序号并保留各自 TF 和时间。
    def encode(self):
        if not self.headers:
            raise ValueError("cannot encode an empty display batch")
        if len(self.headers) == 1:
            return self.single
        header = self.PREFIX + b",".join(self.headers) + self.SUFFIX
        return b"BPXB" + struct.pack("<I", len(header)) + header + b"".join(self.bodies)


# 供独立协议调用方使用同一计量与封装规则，服务器逐候选使用 DisplayBatch。
def encode_displays(envelopes, sequence, max_bytes=float("inf")):
    batch = DisplayBatch(sequence, max_bytes)
    for envelope in envelopes:
        if not batch.append(envelope):
            raise ValueError("encoded display batch exceeds message byte budget")
    return batch.encode()
