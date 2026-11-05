// 单个图表的 canvas 绘制：时间曲线与 XY 曲线、网格刻度、光标读数。

import { useEffect, useRef, useState } from 'react';
import { decimate, formatTick, formatValue, nearest, niceTicks } from './plotStats';
import type { PanelDef } from './plotLayout';
import type { Range, View } from './plotView';
import { seriesLabel } from './seriesLabel';

const MARGIN = { l: 60, r: 14, t: 12, b: 32 };
const INK = '#5b7186'; // 刻度文字
const GRID = '#e9eef3'; // 网格线，比数据线弱
const AXIS = '#b9c6d2';

type Props = { view: View; panel: PanelDef; windowSeconds: number };

// XY 模式默认保持等比例，使轨迹不被拉伸；返回按像素宽高比扩展后的范围。
function equalAspect(range: Range, width: number, height: number): Range {
  const scale = Math.max((range.x1 - range.x0) / width, (range.y1 - range.y0) / height);
  const cx = (range.x0 + range.x1) / 2,
    cy = (range.y0 + range.y1) / 2;
  return {
    x0: cx - (scale * width) / 2,
    x1: cx + (scale * width) / 2,
    y0: cy - (scale * height) / 2,
    y1: cy + (scale * height) / 2,
  };
}

// 绘制一个图表，并在光标位置显示各序列最近样本的读数。
export default function PlotCanvas({ view, panel, windowSeconds }: Props) {
  const wrap = useRef<HTMLDivElement>(null),
    canvas = useRef<HTMLCanvasElement>(null);
  const [size, setSize] = useState({ w: 0, h: 0 }),
    [hover, setHover] = useState<number | null>(null);

  useEffect(() => {
    const element = wrap.current!;
    const observer = new ResizeObserver(() =>
      setSize({ w: element.clientWidth, h: element.clientHeight }),
    );
    observer.observe(element);
    return () => observer.disconnect();
  }, []);

  const pw = Math.max(1, size.w - MARGIN.l - MARGIN.r),
    ph = Math.max(1, size.h - MARGIN.t - MARGIN.b);
  const range = panel.mode === 'xy' ? equalAspect(view.range, pw, ph) : view.range;
  const toX = (value: number) => MARGIN.l + ((value - range.x0) / (range.x1 - range.x0)) * pw;
  const toY = (value: number) => MARGIN.t + (1 - (value - range.y0) / (range.y1 - range.y0)) * ph;

  useEffect(() => {
    const target = canvas.current;
    if (!target || !size.w || !size.h) return;
    const dpr = Math.min(devicePixelRatio || 1, 2);
    target.width = size.w * dpr;
    target.height = size.h * dpr;
    const ctx = target.getContext('2d')!;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, size.w, size.h);
    // 没有数据时不画刻度，避免在虚构范围上显示坐标。
    if (view.empty) return;
    ctx.font = '11px Consolas, "Segoe UI", monospace';
    ctx.fillStyle = INK;
    ctx.textBaseline = 'middle';

    // 纵轴刻度与水平网格。
    const yTicks = niceTicks(range.y0, range.y1, Math.max(2, Math.floor(ph / 44)));
    const yStep = yTicks.length > 1 ? yTicks[1] - yTicks[0] : 1;
    ctx.textAlign = 'right';
    for (const tick of yTicks) {
      const y = toY(tick);
      ctx.strokeStyle = GRID;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(MARGIN.l, Math.round(y) + 0.5);
      ctx.lineTo(size.w - MARGIN.r, Math.round(y) + 0.5);
      ctx.stroke();
      ctx.fillText(formatTick(tick, yStep), MARGIN.l - 8, y);
    }

    // 横轴刻度：时间模式用相对窗口右端的秒数，XY 模式用 X 值。
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    const xTicks =
      panel.mode === 'xy'
        ? niceTicks(range.x0, range.x1, Math.max(2, Math.floor(pw / 90)))
        : niceTicks(-windowSeconds, 0, Math.max(2, Math.floor(pw / 90)));
    const xStep = xTicks.length > 1 ? xTicks[1] - xTicks[0] : 1;
    for (const tick of xTicks) {
      const x = toX(panel.mode === 'xy' ? tick : (view.tEnd ?? 0) + tick);
      ctx.strokeStyle = GRID;
      ctx.beginPath();
      ctx.moveTo(Math.round(x) + 0.5, MARGIN.t);
      ctx.lineTo(Math.round(x) + 0.5, MARGIN.t + ph);
      ctx.stroke();
      ctx.fillText(
        panel.mode === 'xy' ? formatTick(tick, xStep) : tick === 0 ? '现在' : tick + ' s',
        x,
        MARGIN.t + ph + 7,
      );
    }
    ctx.strokeStyle = AXIS;
    ctx.beginPath();
    ctx.moveTo(MARGIN.l, MARGIN.t + ph + 0.5);
    ctx.lineTo(MARGIN.l + pw, MARGIN.t + ph + 0.5);
    ctx.stroke();

    // 数据线裁剪到绘图区内，线宽 2 px，最新点加圆点标记。
    ctx.save();
    ctx.beginPath();
    ctx.rect(MARGIN.l, MARGIN.t, pw, ph);
    ctx.clip();
    ctx.lineJoin = 'round';
    ctx.lineWidth = 2;
    if (panel.mode === 'xy') {
      const color = panel.series[1]?.color ?? '#2a78d6';
      const points = view.xy;
      // 旧段更淡，最新段最深，便于看出运动方向。
      const chunks = 3;
      for (let c = 0; c < chunks; c++) {
        const from = Math.floor((points.length * c) / chunks),
          to = Math.min(points.length, Math.ceil((points.length * (c + 1)) / chunks) + 1);
        ctx.globalAlpha = 0.3 + (0.7 * (c + 1)) / chunks;
        ctx.strokeStyle = color;
        ctx.beginPath();
        points
          .slice(from, to)
          .forEach((p, i) => (i ? ctx.lineTo(toX(p.x), toY(p.y)) : ctx.moveTo(toX(p.x), toY(p.y))));
        ctx.stroke();
      }
      ctx.globalAlpha = 1;
      const last = points[points.length - 1];
      if (last) {
        ctx.fillStyle = color;
        ctx.strokeStyle = '#fff';
        ctx.beginPath();
        ctx.arc(toX(last.x), toY(last.y), 4, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      }
    } else {
      for (const line of view.lines) {
        if (line.series.hidden || !line.points.length) continue;
        const points = decimate(line.points, Math.floor(pw));
        ctx.strokeStyle = line.series.color;
        ctx.beginPath();
        points.forEach((p, i) =>
          i ? ctx.lineTo(toX(p.t), toY(p.v)) : ctx.moveTo(toX(p.t), toY(p.v)),
        );
        ctx.stroke();
        const last = points[points.length - 1];
        ctx.fillStyle = line.series.color;
        ctx.beginPath();
        ctx.arc(toX(last.t), toY(last.v), 3, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    // 光标竖线与最近样本的圆点。
    if (hover !== null && panel.mode === 'time') {
      const t = range.x0 + ((hover - MARGIN.l) / pw) * (range.x1 - range.x0);
      ctx.strokeStyle = '#8196aa';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(Math.round(hover) + 0.5, MARGIN.t);
      ctx.lineTo(Math.round(hover) + 0.5, MARGIN.t + ph);
      ctx.stroke();
      for (const line of view.lines) {
        const point = line.series.hidden ? undefined : nearest(line.points, t);
        if (!point) continue;
        ctx.fillStyle = line.series.color;
        ctx.strokeStyle = '#fff';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(toX(point.t), toY(point.v), 4, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      }
    }
    ctx.restore();
  });

  // 光标处各序列最近样本的读数；时间模式显示相对窗口右端的秒数。
  const tip =
    hover !== null && panel.mode === 'time' && !view.empty
      ? (() => {
          const t = range.x0 + ((hover - MARGIN.l) / pw) * (range.x1 - range.x0);
          const rows = view.lines
            .filter((line) => !line.series.hidden)
            .map((line) => ({ line, point: nearest(line.points, t) }))
            .filter((row) => row.point);
          return { offset: t - (view.tEnd ?? t), rows };
        })()
      : null;

  return (
    <div
      className="plot-canvas"
      ref={wrap}
      onPointerMove={(e) => {
        const rect = e.currentTarget.getBoundingClientRect();
        const x = e.clientX - rect.left;
        setHover(x >= MARGIN.l && x <= size.w - MARGIN.r ? x : null);
      }}
      onPointerLeave={() => setHover(null)}
    >
      <canvas ref={canvas} data-testid="plot-canvas" style={{ width: size.w, height: size.h }} />
      {view.empty && (
        <div className="plot-empty">
          {panel.series.length ? '等待数据' : '在左侧选择话题，点击字段加入曲线'}
        </div>
      )}
      {tip && hover !== null && tip.rows.length > 0 && (
        <div
          className="plot-tip"
          style={{ left: hover > size.w / 2 ? hover - 190 : hover + 14, top: MARGIN.t + 6 }}
        >
          <b>{tip.offset >= -0.05 ? '现在' : tip.offset.toFixed(1) + ' s'}</b>
          {tip.rows.map(({ line, point }) => (
            <span key={line.series.id}>
              <i style={{ background: line.series.color }} />
              <em>{seriesLabel(line.series)}</em>
              <code>{formatValue(point!.v)}</code>
            </span>
          ))}
        </div>
      )}
    </div>
  );
}
