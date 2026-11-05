// 点云着色：单调亮度的连续色带与稳健取值范围。

// 明亮蓝、青、绿、黄连续过渡；最低亮度仍能在深色空间背景上看清。
const STOPS: [number, number, number][] = [
  [0.14, 0.46, 1],
  [0.06, 0.72, 1],
  [0.12, 0.88, 0.75],
  [0.58, 0.95, 0.32],
  [1, 0.98, 0.35],
];

// 把 0 到 1 的归一化数值映射到色带，越界值截到两端。
export function ramp(t: number): [number, number, number] {
  const clamped = Math.min(1, Math.max(0, Number.isFinite(t) ? t : 0));
  const scaled = clamped * (STOPS.length - 1);
  const index = Math.min(STOPS.length - 2, Math.floor(scaled));
  const frac = scaled - index;
  const a = STOPS[index],
    b = STOPS[index + 1];
  return [a[0] + (b[0] - a[0]) * frac, a[1] + (b[1] - a[1]) * frac, a[2] + (b[2] - a[2]) * frac];
}

// 以 CSS 渐变字符串返回色带，供图例使用。
export function rampCss(): string {
  const stops = Array.from({ length: 9 }, (_, i) => {
    const [r, g, b] = ramp(i / 8);
    return `rgb(${Math.round(r * 255)},${Math.round(g * 255)},${Math.round(b * 255)}) ${(i / 8) * 100}%`;
  });
  return 'linear-gradient(90deg,' + stops.join(',') + ')';
}

// 取 2% 到 98% 分位数作为着色范围，避免个别离群点压缩整体对比；点数少时取全范围。
export function robustRange(values: ArrayLike<number>, low = 0.02, high = 0.98): [number, number] {
  const count = values.length;
  if (!count) return [0, 1];
  const sorted = Float32Array.from(values as ArrayLike<number>).sort();
  const lo = sorted[Math.min(count - 1, Math.floor(count * low))];
  const hi = sorted[Math.min(count - 1, Math.floor(count * high))];
  return hi > lo ? [lo, hi] : [lo, lo + 1];
}

// 把十六进制颜色转为 0 到 1 的 RGB 三元组，非法输入回退到琥珀色。
export function hexToRgb(hex: string): [number, number, number] {
  const match = /^#?([0-9a-f]{6})$/i.exec(hex.trim());
  if (!match) return [1, 0.74, 0.35];
  const value = parseInt(match[1], 16);
  return [(value >> 16) / 255, ((value >> 8) & 255) / 255, (value & 255) / 255];
}

// 与 RViz getRainbowColor 的六段 RGB 规则一致，value=1 为红，value=0 为紫。
export function rvizRainbow(value: number): [number, number, number] {
  const h = Math.min(1, Math.max(0, value)) * 5 + 1;
  const i = Math.floor(h);
  const fraction = h - i;
  const n = i % 2 === 0 ? fraction : 1 - fraction;
  if (i <= 1) return [n, 0, 1];
  if (i === 2) return [0, n, 1];
  if (i === 3) return [0, 1, n];
  if (i === 4) return [n, 1, 0];
  return [1, n, 0];
}

// 生成与实际点颜色相同的图例；t=0 和 t=1 对应当前数值范围的低端和高端。
export function colorRampCss(sample: (t: number) => [number, number, number]) {
  return (
    'linear-gradient(90deg,' +
    Array.from({ length: 21 }, (_, i) => {
      const rgb = sample(i / 20).map((v) => Math.round(v * 255));
      return `rgb(${rgb.join(',')}) ${i * 5}%`;
    }).join(',') +
    ')'
  );
}

// RViz 自动范围使用每条消息的全部值；不做分位数裁剪。
export function fullRange(values: ArrayLike<number>): [number, number] {
  if (!values.length) return [0, 0];
  let lo = Infinity,
    hi = -Infinity;
  for (let i = 0; i < values.length; i++) {
    lo = Math.min(lo, values[i]);
    hi = Math.max(hi, values[i]);
  }
  return [lo, hi];
}
