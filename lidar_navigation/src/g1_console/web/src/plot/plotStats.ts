// 曲线数据的纯函数：窗口截取、按像素抽样、统计量和坐标刻度。

import type { PlotSample } from '../api/types';

export type Point = { t: number; v: number };

// 在按时间升序的样本中二分查找第一个时间不小于 t 的位置。
export function lowerBound(samples: PlotSample[], t: number): number {
  let lo = 0,
    hi = samples.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (samples[mid][0] < t) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

// 取时间窗口 [from, to] 内含有该字段的样本，返回按时间升序的点。
export function extractSeries(
  samples: PlotSample[],
  path: string,
  from: number,
  to: number,
): Point[] {
  const out: Point[] = [];
  for (let i = lowerBound(samples, from); i < samples.length; i++) {
    const [t, values] = samples[i];
    if (t > to) break;
    const v = values[path];
    if (v !== undefined && Number.isFinite(v)) out.push({ t, v });
  }
  return out;
}

// 按绘图宽度把点分桶，每桶保留首、尾、最小和最大值，使画面保留尖峰且点数与窗口样本数无关。
export function decimate(points: Point[], buckets: number): Point[] {
  if (buckets < 1 || points.length <= buckets * 4) return points;
  const t0 = points[0].t,
    span = points[points.length - 1].t - t0 || 1;
  const out: Point[] = [];
  let index = 0;
  while (index < points.length) {
    const bucket = Math.min(buckets - 1, Math.floor(((points[index].t - t0) / span) * buckets));
    let end = index;
    let min = points[index],
      max = points[index];
    while (
      end < points.length &&
      Math.min(buckets - 1, Math.floor(((points[end].t - t0) / span) * buckets)) === bucket
    ) {
      if (points[end].v < min.v) min = points[end];
      if (points[end].v > max.v) max = points[end];
      end++;
    }
    const picked = new Set([points[index], min, max, points[end - 1]]);
    out.push(...[...picked].sort((a, b) => a.t - b.t));
    index = end;
  }
  return out;
}

export type Stats = { last?: number; min?: number; max?: number; mean?: number; count: number };

// 计算窗口内最新值、最小、最大和平均值；没有点时只返回 count 0。
export function seriesStats(points: Point[]): Stats {
  if (!points.length) return { count: 0 };
  let min = Infinity,
    max = -Infinity,
    sum = 0;
  for (const point of points) {
    min = Math.min(min, point.v);
    max = Math.max(max, point.v);
    sum += point.v;
  }
  return {
    last: points[points.length - 1].v,
    min,
    max,
    mean: sum / points.length,
    count: points.length,
  };
}

// 找到时间最接近 t 的点，用于光标读数；点集为空时返回 undefined。
export function nearest(points: Point[], t: number): Point | undefined {
  if (!points.length) return undefined;
  let lo = 0,
    hi = points.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (points[mid].t < t) lo = mid + 1;
    else hi = mid;
  }
  const before = points[Math.max(0, lo - 1)],
    after = points[lo];
  return Math.abs(before.t - t) <= Math.abs(after.t - t) ? before : after;
}

// 按 1、2、5 倍十的幂选择步长，返回覆盖 [min, max] 的刻度，数量约为 target。
export function niceTicks(min: number, max: number, target = 5): number[] {
  if (!(max > min)) return [min];
  const raw = (max - min) / Math.max(1, target);
  const power = Math.pow(10, Math.floor(Math.log10(raw)));
  const step = [1, 2, 5, 10].map((m) => m * power).find((s) => s >= raw) ?? raw;
  const ticks: number[] = [];
  for (let v = Math.ceil(min / step) * step; v <= max + step * 1e-9; v += step)
    ticks.push(Number(v.toPrecision(12)));
  return ticks;
}

// 数值转文字：大数取整，小数保留三位有效数字，极小值用科学计数。
export function formatValue(value: number | undefined): string {
  if (value === undefined || !Number.isFinite(value)) return '—';
  const a = Math.abs(value);
  if (a === 0) return '0';
  if (a >= 1000) return value.toFixed(0);
  if (a >= 100) return value.toFixed(1);
  if (a >= 1) return value.toFixed(2);
  if (a >= 0.001) return value.toPrecision(3).replace(/\.?0+$/, '');
  return value.toExponential(1);
}

// 把刻度值按步长小数位格式化，保证同一坐标轴上的刻度位数一致。
export function formatTick(value: number, step: number): string {
  if (!(step > 0)) return formatValue(value);
  const decimals = Math.min(6, Math.max(0, -Math.floor(Math.log10(step) + 1e-9)));
  if (Math.abs(value) >= 1e5) return value.toExponential(1);
  // 消除 -0 与 -0.0，刻度不显示负零。
  return value.toFixed(decimals).replace(/^-(0(\.0+)?)$/, '$1');
}
