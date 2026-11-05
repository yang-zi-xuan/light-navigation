// 浏览器端曲线样本库：可变环形存储，按帧合并通知，样本数与时长均有上限。

import type { PlotBatch, PlotSample } from '../api/types';

export const MAX_SAMPLES = 6000; // 单话题保留的样本数上限。
export const MAX_SECONDS = 120; // 单话题保留的最长时间，单位 s。

export class PlotStore {
  samples = new Map<string, PlotSample[]>();
  fields = new Map<string, string[]>();
  version = 0;
  private listeners = new Set<() => void>();
  private pending = 0;

  // 写入一批样本：丢弃时间不递增的重复项，按样本数和时长裁剪，再请求一次合并通知。
  ingest(batch: PlotBatch) {
    const list = this.samples.get(batch.topic) ?? [];
    for (const sample of batch.samples) {
      const last = list[list.length - 1];
      if (!last || sample[0] > last[0]) list.push(sample);
    }
    if (list.length) {
      const horizon = list[list.length - 1][0] - MAX_SECONDS;
      let drop = Math.max(0, list.length - MAX_SAMPLES);
      while (drop < list.length && list[drop][0] < horizon) drop++;
      if (drop) list.splice(0, drop);
    }
    this.samples.set(batch.topic, list);
    if (batch.fields) this.fields.set(batch.topic, batch.fields);
    this.notify();
  }

  // 清空某话题的样本；topic 缺省时清空全部，字段表保留以便继续选择。
  clear(topic?: string) {
    if (topic) this.samples.delete(topic);
    else this.samples.clear();
    this.notify();
  }

  // 话题不再被页面持有时同时移除样本和字段表。
  forget(topic: string) {
    this.samples.delete(topic);
    this.fields.delete(topic);
    this.notify();
  }

  // 返回话题最新样本的时间；没有样本时为 undefined。
  latest(topic: string): number | undefined {
    const list = this.samples.get(topic);
    return list?.length ? list[list.length - 1][0] : undefined;
  }

  // 登记变化监听，返回取消函数；通知在动画帧内合并，高频样本不会导致逐条重绘。
  subscribe(listener: () => void) {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  private notify() {
    this.version++;
    if (this.pending) return;
    this.pending = requestAnimationFrame(() => {
      this.pending = 0;
      this.listeners.forEach((listener) => listener());
    });
  }
}
