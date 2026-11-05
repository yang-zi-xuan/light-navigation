// 把样本库和图表定义整理成一次绘制所需的序列、范围和统计，不涉及 DOM。

import type { PlotSample } from '../api/types';
import type { PanelDef, SeriesDef } from './plotLayout';
import { extractSeries, nearest, seriesStats, type Point, type Stats } from './plotStats';

export type Line = { series: SeriesDef; points: Point[]; stats: Stats };
export type XyPoint = { x: number; y: number; t: number };
export type Range = { x0: number; x1: number; y0: number; y1: number };

export type View = {
  tEnd?: number; // 窗口右端点；没有任何样本时为 undefined。
  lines: Line[];
  xy: XyPoint[];
  range: Range;
  empty: boolean;
};

export type Source = {
  samples: (topic: string) => PlotSample[] | undefined;
  latest: (topic: string) => number | undefined;
};

// 给范围两端加 8% 的留白；上下限相同时按量级展开，避免除零。
function pad(low: number, high: number): [number, number] {
  if (!(high > low)) {
    const spread = Math.max(Math.abs(low) * 0.05, 1);
    return [low - spread, high + spread];
  }
  const margin = (high - low) * 0.08;
  return [low - margin, high + margin];
}

// 时间曲线：窗口右端取各序列话题最新样本时间的最大值，暂停时使用冻结的右端点。
export function buildView(
  source: Source,
  panel: PanelDef,
  windowSeconds: number,
  frozenEnd?: number,
): View {
  const latest = panel.series
    .map((series) => source.latest(series.topic))
    .filter((t): t is number => t !== undefined);
  const tEnd = frozenEnd ?? (latest.length ? Math.max(...latest) : undefined);
  const range: Range = { x0: 0, x1: 1, y0: -1, y1: 1 };
  if (tEnd === undefined) return { lines: [], xy: [], range, empty: true };
  const from = tEnd - windowSeconds;
  const lines = panel.series.map((series) => {
    const points = extractSeries(source.samples(series.topic) ?? [], series.path, from, tEnd);
    return { series, points, stats: seriesStats(points) };
  });

  if (panel.mode === 'xy') {
    const xy = pairXy(lines);
    if (xy.length) {
      [range.x0, range.x1] = pad(Math.min(...xy.map((p) => p.x)), Math.max(...xy.map((p) => p.x)));
      [range.y0, range.y1] = pad(Math.min(...xy.map((p) => p.y)), Math.max(...xy.map((p) => p.y)));
    }
    return { tEnd, lines, xy, range, empty: !xy.length };
  }

  range.x0 = from;
  range.x1 = tEnd;
  const values = lines
    .filter((line) => !line.series.hidden)
    .flatMap((line) => line.points.map((p) => p.v));
  if (values.length) {
    let low = Infinity,
      high = -Infinity;
    for (const value of values) {
      low = Math.min(low, value);
      high = Math.max(high, value);
    }
    [range.y0, range.y1] = pad(low, high);
  }
  if (panel.yMin !== undefined && panel.yMax !== undefined && panel.yMax > panel.yMin) {
    range.y0 = panel.yMin;
    range.y1 = panel.yMax;
  }
  return { tEnd, lines, xy: [], range, empty: !values.length };
}

// XY 配对：第一条序列作 X，第二条作 Y；不同话题时取时间最近且相差不超过 0.5 s 的 Y 值。
export function pairXy(lines: Line[]): XyPoint[] {
  if (lines.length < 2) return [];
  const [xs, ys] = [lines[0].points, lines[1].points];
  const result: XyPoint[] = [];
  for (const point of xs) {
    const match = nearest(ys, point.t);
    if (match && Math.abs(match.t - point.t) <= 0.5)
      result.push({ x: point.v, y: match.v, t: point.t });
  }
  return result;
}

// 导出窗口内全部可见序列为长格式 CSV：时间、话题、字段、值；字段名含逗号或引号时加引号转义。
export function toCsv(views: { panel: PanelDef; view: View }[]): string {
  const quote = (text: string) =>
    /[",\n]/.test(text) ? '"' + text.replace(/"/g, '""') + '"' : text;
  const rows = ['unix_time_s,topic,field,value'];
  for (const { view } of views)
    for (const line of view.lines) {
      if (line.series.hidden) continue;
      for (const point of line.points)
        rows.push(
          [
            point.t.toFixed(6),
            quote(line.series.topic),
            quote(line.series.path),
            String(point.v),
          ].join(','),
        );
    }
  return rows.join('\n') + '\n';
}
