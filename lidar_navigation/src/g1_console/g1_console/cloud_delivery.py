"""每个客户端独立调节点数据预算，过载时保留扫描时间片并在帧内抽样。"""

from collections import deque


class CloudDelivery:
    def __init__(self, maximum_bytes_per_second):
        self.maximum = maximum_bytes_per_second
        self.budget = min(self.maximum, 512 * 1024)
        self.minimum = min(self.maximum, 64 * 1024)
        self.pending = {}
        self.base_rtt = float("inf")
        self.healthy_since = None
        self.last_increase = float("-inf")
        self.last_decrease = float("-inf")
        self.last_ack_at = None
        self.rates = {}

    # 用约一秒的源计数差估计扫描速率，避免 DDS 突发回调的瞬时倒数改变抽样密度。
    def source_rate(self, envelope):
        key = envelope.get("layer_id", "cloud")
        samples = self.rates.setdefault(key, deque(maxlen=2048))
        now, sequence = envelope["received_at"], envelope.get(
            "source_sequence", envelope["revision"]
        )
        samples.append((now, sequence))
        while len(samples) > 2 and samples[1][0] < now - 1.0:
            samples.popleft()
        elapsed = now - samples[0][0]
        return (
            max(1.0, min(2000.0, (sequence - samples[0][1]) / elapsed)) if elapsed > 0.25 else 100.0
        )

    # 记录批次发送时刻，反馈只属于当前客户端，不改变共享转换历史。
    def sent(self, sequence, now):
        self.pending[sequence] = now

    # now、健康期及收缩间隔均使用服务器单调秒值，空闲不计入连续健康反馈。
    def acknowledge(self, sequence, now):
        sent = [at for key, at in self.pending.items() if key <= sequence]
        self.pending = {key: at for key, at in self.pending.items() if key > sequence}
        if not sent:
            return
        if self.last_ack_at is not None and now - self.last_ack_at > 1.0:
            self.healthy_since = None
        self.last_ack_at = now
        # 累计 ACK 仍需承担最早未确认批次的等待，较新批次不能掩盖队列积压。
        delay = max(0.0, now - min(sent))
        self.base_rtt = min(self.base_rtt, delay)
        if delay > max(0.25, self.base_rtt * 2.5):
            self.healthy_since = None
            # 首次异常立即收缩，持续异常按秒节流，避免每个 RTT 连续压低预算。
            if now - self.last_decrease >= 1.0:
                self.budget = max(self.minimum, self.budget * 0.7)
                self.last_decrease = now
        elif delay < max(0.15, self.base_rtt * 1.5):
            if self.healthy_since is None:
                self.healthy_since = now
            if now - self.healthy_since >= 5.0 and now - self.last_increase >= 5.0:
                self.budget = min(self.maximum, self.budget * 1.05)
                self.last_increase = now
        else:
            self.healthy_since = None

    # 每帧都有显示预算，旋转抽样相位，保持原字段、端序和本帧 TF。
    def sample(self, envelope, cloud_layers, remaining_bytes, rate_limited=True, rate_budget=None):
        message = envelope.get("message") or {}
        data = message.get("data")
        if not isinstance(data, bytes):
            return envelope
        step, width, height = message["point_step"], message["width"], message["height"]
        count = width * height
        # 最新快照没有后续扫描补齐，只使用包预算，不套用初次接收的 100 Hz 默认值。
        target = (
            min(self.budget, rate_budget if rate_budget is not None else self.budget)
            / max(1, cloud_layers) / self.source_rate(envelope)
            if rate_limited
            else remaining_bytes
        )
        limit = min(max(1, remaining_bytes // step), max(1, round(target / step)))
        phase = int(envelope.get("source_sequence", envelope["revision"])) % max(1, count)
        # 精确选择 limit 个均匀分布的点，避免 ceil 步长在临界值上让密度突然下降。
        indices = (
            range(count) if count <= limit else [(i * count + phase) // limit for i in range(limit)]
        )
        sampled = len(indices)
        if sampled < count or len(data) > limit * step:
            data = b"".join(
                data[
                    (i // width) * message["row_step"]
                    + (i % width) * step : (i // width) * message["row_step"]
                    + (i % width + 1) * step
                ]
                for i in indices
            )
            message = {
                **message,
                "data": data,
                "width": sampled,
                "height": 1,
                "row_step": sampled * step,
            }
        return {
            **envelope,
            "message": message,
            "stream_source_points": count,
            "stream_sampled_points": count - sampled,
            **({"stream_bytes_per_second": int(self.budget)} if rate_limited else {}),
        }
