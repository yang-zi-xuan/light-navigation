// 曲线统计回归：窗口截取、抽样保留尖峰、统计量、刻度与数值格式。

import { describe, expect, it } from 'vitest';
import {
  decimate,
  extractSeries,
  formatTick,
  formatValue,
  lowerBound,
  nearest,
  niceTicks,
  seriesStats,
  type Point,
} from './plotStats';
import type { PlotSample } from '../api/types';

const samples: PlotSample[] = Array.from({ length: 11 }, (_, i) => [i, { a: i * 2, b: -i }]);

describe('plot statistics', () => {
  // 二分查找返回第一个不早于目标时间的下标，窗口两端包含边界样本。
  it('slices a time window by binary search', () => {
    expect(lowerBound(samples, 3.5)).toBe(4);
    const points = extractSeries(samples, 'a', 2, 5);
    expect(points.map((p) => p.t)).toEqual([2, 3, 4, 5]);
    expect(points.map((p) => p.v)).toEqual([4, 6, 8, 10]);
    expect(extractSeries(samples, 'missing', 0, 10)).toEqual([]);
  });

  // 缺字段和非有限值不进入序列，避免折线出现 NaN 断点。
  it('skips samples without a finite value', () => {
    const rows: PlotSample[] = [
      [0, { a: 1 }],
      [1, {}],
      [2, { a: NaN }],
      [3, { a: 4 }],
    ];
    expect(extractSeries(rows, 'a', 0, 3).map((p) => p.v)).toEqual([1, 4]);
  });

  // 抽样后点数随桶数而不是样本数增长，且每个桶的最大最小值保留。
  it('decimates by pixel bucket while keeping extrema', () => {
    const points: Point[] = Array.from({ length: 20000 }, (_, i) => ({
      t: i,
      v: i === 7777 ? 500 : i === 12345 ? -500 : Math.sin(i / 50),
    }));
    const reduced = decimate(points, 100);
    expect(reduced.length).toBeLessThanOrEqual(100 * 4);
    expect(Math.max(...reduced.map((p) => p.v))).toBe(500);
    expect(Math.min(...reduced.map((p) => p.v))).toBe(-500);
    expect(reduced.every((p, i) => i === 0 || p.t >= reduced[i - 1].t)).toBe(true);
    // 点数不多时原样返回。
    expect(decimate(points.slice(0, 50), 100)).toHaveLength(50);
  });

  // 统计窗口内最新、最小、最大和平均；空窗口只给出 count。
  it('computes stats', () => {
    expect(seriesStats([])).toEqual({ count: 0 });
    const stats = seriesStats([1, 5, 3].map((v, t) => ({ t, v })));
    expect(stats).toEqual({ last: 3, min: 1, max: 5, mean: 3, count: 3 });
  });

  // 光标时间落在两点之间时取更近的点。
  it('finds the nearest point', () => {
    const points = [0, 1, 2, 10].map((t) => ({ t, v: t }));
    expect(nearest(points, 1.4)?.t).toBe(1);
    expect(nearest(points, 7)?.t).toBe(10);
    expect(nearest([], 1)).toBeUndefined();
  });

  // 刻度步长取 1、2、5 的十的幂，并全部落在范围内。
  it('chooses nice ticks', () => {
    expect(niceTicks(0, 10, 5)).toEqual([0, 2, 4, 6, 8, 10]);
    const ticks = niceTicks(-0.3, 0.7, 5);
    expect(ticks[0]).toBeGreaterThanOrEqual(-0.3);
    expect(ticks[ticks.length - 1]).toBeLessThanOrEqual(0.7 + 1e-9);
    expect(niceTicks(1, 1)).toEqual([1]);
  });

  // 刻度文字位数一致，数值文字按量级取有效位。
  it('formats values', () => {
    expect(formatTick(0.5, 0.1)).toBe('0.5');
    expect(formatTick(2, 1)).toBe('2');
    expect(formatValue(undefined)).toBe('—');
    expect(formatValue(1234.56)).toBe('1235');
    expect(formatValue(3.14159)).toBe('3.14');
    expect(formatValue(0.012345)).toBe('0.0123');
    expect(formatValue(0.00001234)).toBe('1.2e-5');
  });
});
