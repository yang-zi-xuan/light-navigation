// React 一次提交之前的有界输入队列，点云保留每帧，其他图层只需最新消息。
import type { Display } from './types';
import { FrameRate } from './frameRate';

const pointCount = (data: Display) =>
  Math.min(50000, Math.max(0, Number(data.message?.width) * Number(data.message?.height) || 0));

export class DisplayBuffer {
  private pending = new Map<string, Display[]>();
  private rates = new Map<string, FrameRate>();
  private dropped = new Map<string, number>();
  private revisions = new Map<string, number>();
  // 每层只保存最新源样本。重连先发送最新缓存，首次显示时间跨连接保留。
  private cloudReceipts = new Map<string, { source: string; at: number }>();

  ingest(data: Display, now: number) {
    const id = data.layer_id || data.topic;
    if (data.revision !== undefined) {
      if (data.revision <= (this.revisions.get(id) ?? 0)) return;
      this.revisions.set(id, data.revision);
    }
    const rate = this.rates.get(id) ?? new FrameRate();
    this.rates.set(id, rate);
    const cloud = data.type.endsWith('/PointCloud2');
    const source =
      cloud && (data.source_sequence !== undefined || data.revision !== undefined)
        ? JSON.stringify([
            data.topic,
            data.source_type ?? data.type,
            data.frame,
            data.received_at,
            data.source_sequence ?? data.revision,
          ])
        : undefined;
    const receipt = this.cloudReceipts.get(id);
    const firstArrival = source && receipt?.source === source ? receipt.at : now;
    if (source && data.message && !data.error)
      this.cloudReceipts.set(id, { source, at: firstArrival });
    const next: Display = {
      ...data,
      localTime: now,
      cloud_received_at_ms: cloud ? firstArrival : undefined,
      cloud_source_id: source,
      browser_receive_hz: rate.mark(now),
      browser_receive_count: rate.count,
    };
    const previous = this.pending.get(id) ?? [];
    // 点云错误帧也保留在批次中，交给场景逐帧报告，不能覆盖此前尚未提交的有效帧。
    const frames = cloud ? previous : [];
    frames.push(next);
    let points = frames.reduce((sum, frame) => sum + pointCount(frame), 0);
    while (frames.length > 512 || (points > 2000000 && frames.length > 1)) {
      points -= pointCount(frames.shift()!);
      this.dropped.set(id, (this.dropped.get(id) ?? 0) + 1);
    }
    next.browser_dropped_frames = this.dropped.get(id) ?? 0;
    this.pending.set(id, frames);
  }

  flush() {
    const updates = new Map<string, Display>();
    for (const [id, frames] of this.pending) {
      const data = frames[frames.length - 1];
      updates.set(id, data.type.endsWith('/PointCloud2') ? { ...data, batch: [...frames] } : data);
    }
    return updates;
  }

  // React 提交后才移除对应帧。对象身份防止旧连接的提交确认新连接序号。
  consume(displays: Map<string, Display>) {
    let sequence = 0;
    for (const [id, display] of displays) {
      const frames = this.pending.get(id);
      const committed = display.batch?.at(-1) ?? display;
      if (!frames?.includes(committed)) continue;
      const count = committed.browser_receive_count!;
      const remaining = frames.filter((frame) => {
        if (frame.browser_receive_count! > count) return true;
        sequence = Math.max(sequence, frame.stream_sequence ?? 0);
        return false;
      });
      if (remaining.length) this.pending.set(id, remaining);
      else this.pending.delete(id);
    }
    return sequence;
  }

  clear(resetStatistics = true) {
    this.pending.clear();
    this.revisions.clear();
    if (resetStatistics) {
      this.rates.clear();
      this.dropped.clear();
      this.cloudReceipts.clear();
    }
  }
}
