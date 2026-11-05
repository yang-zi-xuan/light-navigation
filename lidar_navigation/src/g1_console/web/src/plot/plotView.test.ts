// 图表视图与布局回归：颜色分配、窗口范围、锁定纵轴、XY 配对与 CSV 导出。

import { describe, expect, it } from 'vitest';
import { buildView, pairXy, toCsv, type Source } from './plotView';
import {
  addSeries,
  defaultLayout,
  desiredTopics,
  MAX_SERIES,
  removeSeries,
  SERIES_COLORS,
  toggleSeries,
} from './plotLayout';
import type { PlotSample } from '../api/types';

const data: Record<string, PlotSample[]> = {
  '/a': Array.from({ length: 101 }, (_, i) => [i / 10, { x: i / 10, y: Math.sin(i / 10) }]),
  '/b': [[5, { z: 9 }]],
};
const source: Source = {
  samples: (topic) => data[topic],
  latest: (topic) => data[topic]?.at(-1)?.[0],
};

describe('plot layout', () => {
  // 颜色按固定顺序取用，删除序列后新增的序列取第一个空闲颜色，已有序列颜色不变。
  it('assigns stable colors and rejects duplicates', () => {
    let layout = defaultLayout();
    const panel = layout.panels[0].id;
    layout = addSeries(layout, panel, '/a', 'x');
    layout = addSeries(layout, panel, '/a', 'y');
    layout = addSeries(layout, panel, '/a', 'y');
    expect(layout.panels[0].series.map((s) => s.color)).toEqual(SERIES_COLORS.slice(0, 2));
    const first = layout.panels[0].series[0].id;
    layout = removeSeries(layout, panel, first);
    layout = addSeries(layout, panel, '/b', 'z');
    expect(layout.panels[0].series.map((s) => s.color)).toEqual([
      SERIES_COLORS[1],
      SERIES_COLORS[0],
    ]);
    expect(desiredTopics(layout).sort()).toEqual(['/a', '/b']);
  });

  // 单个图表最多容纳颜色数量的序列。
  it('limits series per panel', () => {
    let layout = defaultLayout();
    for (let i = 0; i < MAX_SERIES + 3; i++)
      layout = addSeries(layout, layout.active, '/a', 'f' + i);
    expect(layout.panels[0].series).toHaveLength(MAX_SERIES);
  });

  // 切换隐藏只改标志，不删除序列。
  it('toggles visibility', () => {
    let layout = defaultLayout();
    layout = addSeries(layout, layout.active, '/a', 'x');
    const id = layout.panels[0].series[0].id;
    layout = toggleSeries(layout, layout.active, id);
    expect(layout.panels[0].series[0].hidden).toBe(true);
  });
});

describe('buildView', () => {
  // 窗口右端取最新样本时间，只包含窗口内的点，纵轴带留白。
  it('limits to the window and pads the range', () => {
    let layout = defaultLayout();
    layout = addSeries(layout, layout.active, '/a', 'y');
    const view = buildView(source, layout.panels[0], 2);
    expect(view.tEnd).toBeCloseTo(10);
    expect(view.lines[0].points[0].t).toBeGreaterThanOrEqual(8 - 1e-9);
    expect(view.range.x1 - view.range.x0).toBeCloseTo(2);
    const values = view.lines[0].points.map((p) => p.v);
    expect(view.range.y0).toBeLessThan(Math.min(...values));
    expect(view.range.y1).toBeGreaterThan(Math.max(...values));
  });

  // 暂停时窗口固定在冻结时刻，之后到达的样本不改变窗口；锁定纵轴时范围取锁定值。
  it('supports frozen windows and locked axes', () => {
    let layout = defaultLayout();
    layout = addSeries(layout, layout.active, '/a', 'x');
    const panel = { ...layout.panels[0], yMin: -1, yMax: 20 };
    const view = buildView(source, panel, 3, 6);
    expect(view.tEnd).toBe(6);
    expect(view.lines[0].points.at(-1)!.t).toBeLessThanOrEqual(6);
    expect([view.range.y0, view.range.y1]).toEqual([-1, 20]);
  });

  // 没有样本时报告 empty，而不是返回虚构范围上的空曲线。
  it('reports empty without samples', () => {
    let layout = defaultLayout();
    layout = addSeries(layout, layout.active, '/missing', 'v');
    expect(buildView(source, layout.panels[0], 10).empty).toBe(true);
  });

  // XY 模式用同话题同时刻的两个字段配对；不同话题时超过 0.5 s 的匹配被丢弃。
  it('pairs XY series by time', () => {
    let layout = defaultLayout();
    layout = addSeries(layout, layout.active, '/a', 'x');
    layout = addSeries(layout, layout.active, '/a', 'y');
    const panel = { ...layout.panels[0], mode: 'xy' as const };
    const view = buildView(source, panel, 100);
    expect(view.xy).toHaveLength(101);
    expect(view.xy[10]).toMatchObject({ x: 1, y: Math.sin(1) });
    const far = pairXy([
      { series: panel.series[0], points: [{ t: 0, v: 1 }], stats: { count: 1 } },
      { series: panel.series[1], points: [{ t: 2, v: 1 }], stats: { count: 1 } },
    ]);
    expect(far).toEqual([]);
  });

  // CSV 为长格式，隐藏序列不导出，含逗号的字段名加引号。
  it('exports visible series as CSV', () => {
    let layout = defaultLayout();
    layout = addSeries(layout, layout.active, '/a', 'x');
    layout = addSeries(layout, layout.active, '/b', 'z');
    layout = toggleSeries(layout, layout.active, layout.panels[0].series[1].id);
    const view = buildView(source, layout.panels[0], 1);
    const csv = toCsv([{ panel: layout.panels[0], view }])
      .trim()
      .split('\n');
    expect(csv[0]).toBe('unix_time_s,topic,field,value');
    expect(csv.length).toBeGreaterThan(5);
    expect(csv.every((row, i) => i === 0 || row.includes('/a,x,'))).toBe(true);
    const quoted = toCsv([
      {
        panel: layout.panels[0],
        view: {
          ...view,
          lines: [
            {
              series: { id: 's', topic: '/t', path: 'a,b', color: '#000' },
              points: [{ t: 1, v: 2 }],
              stats: { count: 1 },
            },
          ],
        },
      },
    ]);
    expect(quoted).toContain('"a,b"');
  });
});
