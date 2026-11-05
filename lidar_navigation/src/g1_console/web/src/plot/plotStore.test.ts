// 样本库回归：去重、按数量与时长裁剪、字段表和变更通知。

import { beforeEach, describe, expect, it, vi } from 'vitest';
import { MAX_SAMPLES, MAX_SECONDS, PlotStore } from './plotStore';
import type { PlotBatch } from '../api/types';

const batch = (times: number[], fields?: string[]): PlotBatch => ({
  kind: 'plot',
  topic: '/x',
  samples: times.map((t) => [t, { v: t }]),
  fields,
});

describe('PlotStore', () => {
  beforeEach(() => {
    vi.stubGlobal('requestAnimationFrame', (callback: () => void) => setTimeout(callback, 0));
  });

  // 重复和倒退的时间戳被丢弃，样本保持严格递增。
  it('keeps timestamps strictly increasing', () => {
    const store = new PlotStore();
    store.ingest(batch([1, 2, 2, 1.5, 3]));
    expect(store.samples.get('/x')!.map((s) => s[0])).toEqual([1, 2, 3]);
    expect(store.latest('/x')).toBe(3);
  });

  // 超过样本数上限时丢弃最旧样本。
  it('trims by sample count', () => {
    const store = new PlotStore();
    store.ingest(batch(Array.from({ length: MAX_SAMPLES + 50 }, (_, i) => i * 0.001)));
    const list = store.samples.get('/x')!;
    expect(list).toHaveLength(MAX_SAMPLES);
    expect(list[0][0]).toBeCloseTo(0.05, 6);
  });

  // 超过保留时长的样本被丢弃，字段表随批次更新。
  it('trims by age and records fields', () => {
    const store = new PlotStore();
    store.ingest(batch([0, 10, MAX_SECONDS + 50], ['v']));
    expect(store.samples.get('/x')!.map((s) => s[0])).toEqual([MAX_SECONDS + 50]);
    expect(store.fields.get('/x')).toEqual(['v']);
  });

  // 同一帧内的多次写入只触发一次监听通知；forget 同时清除样本和字段。
  it('coalesces notifications and forgets topics', async () => {
    const store = new PlotStore();
    const listener = vi.fn();
    const stop = store.subscribe(listener);
    store.ingest(batch([1], ['v']));
    store.ingest(batch([2]));
    await new Promise((resolve) => setTimeout(resolve, 5));
    expect(listener).toHaveBeenCalledTimes(1);
    store.forget('/x');
    expect(store.samples.has('/x') || store.fields.has('/x')).toBe(false);
    stop();
  });
});
