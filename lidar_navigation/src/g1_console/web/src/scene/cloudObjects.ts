// 点云与激光扫描的着色和 Points 对象生成。

import * as THREE from 'three';
import { decodeCloudChannels, decodeScan, type Cloud, type ScanMessage } from './decode';
import { colorRampCss, fullRange, hexToRgb, ramp, robustRange, rvizRainbow } from './colormap';
import type { LayerStyle } from './style';
import type { Display } from '../api/types';
import { createCloudObject, pointMaterial, setCloudCount } from './cloudGeometry';

export { pointMaterial } from './cloudGeometry';

export type Legend = { title: string; min: number; max: number; unit: string; css?: string };

export type Colored = { colors: Float32Array; legend?: Legend; warnings: string[] };

// 按样式选择着色通道并生成逐点颜色；缺少所需字段时回退到高度着色并给出说明。
export function colorPoints(
  positions: Float32Array,
  intensity: Float32Array | undefined,
  rgb: Float32Array | undefined,
  style: LayerStyle,
  transform?: Display['transform'],
): Colored {
  const count = positions.length / 3;
  const warnings: string[] = [];
  let mode = style.colorBy;
  if (mode === 'auto')
    mode = rgb ? 'rgb' : intensity || style.color_transformer === 'rviz' ? 'intensity' : 'height';
  // RViz 先初始化白色；缺少 Intensity 通道时颜色变换没有写入，白色保持原样。
  if (
    style.color_transformer === 'rviz' &&
    ((mode === 'intensity' && !intensity) || (mode === 'rgb' && !rgb))
  ) {
    return {
      colors: new Float32Array(positions.length).fill(1),
      warnings: [
        `点云没有 ${mode === 'intensity' ? style.channel_name : 'rgb'} 字段，按 RViz 保留白色`,
      ],
    };
  }
  if (mode === 'rgb' && !rgb) {
    warnings.push('点云没有 rgb 字段，已改用高度着色');
    mode = 'height';
  }
  if (mode === 'intensity' && !intensity) {
    warnings.push('点云没有 intensity 字段，已改用高度着色');
    mode = 'height';
  }
  const colors = new Float32Array(positions.length);
  if (mode === 'rgb') {
    colors.set(rgb!);
    return { colors, warnings };
  }
  if (mode === 'flat') {
    const [r, g, b] = hexToRgb(style.color);
    for (let i = 0; i < count; i++) colors.set([r, g, b], i * 3);
    return { colors, warnings };
  }

  // 高度使用固定公共色标，保证不同扫描帧的同一高度颜色一致。
  const values = new Float32Array(count);
  const fixed = new THREE.Vector3();
  const rotation = transform ? new THREE.Quaternion().copy(transform.rotation) : undefined;
  for (let i = 0; i < count; i++) {
    const x = positions[i * 3],
      y = positions[i * 3 + 1],
      z = positions[i * 3 + 2];
    if (mode === 'height' && style.color_transformer === 'rviz') {
      fixed.set(x, y, z);
      if (style.use_fixed_frame && rotation && transform)
        fixed.applyQuaternion(rotation).add(transform.translation);
      values[i] = fixed[style.axis];
    } else {
      values[i] =
        mode === 'intensity' ? intensity![i] : mode === 'distance' ? Math.hypot(x, y, z) : z;
    }
  }
  if (style.color_transformer === 'rviz') return rvizColors(values, mode, style, warnings);
  const [lo, hi] =
    mode === 'height' ? [style.height_min_m, style.height_max_m] : robustRange(values);
  for (let i = 0; i < count; i++) colors.set(ramp((values[i] - lo) / (hi - lo)), i * 3);
  const title = mode === 'intensity' ? '强度' : mode === 'distance' ? '距离' : '高度 z';
  return {
    colors,
    legend: {
      title,
      min: lo,
      max: hi,
      unit: mode === 'intensity' ? '' : 'm',
      css: colorRampCss(ramp),
    },
    warnings,
  };
}

// Intensity 与 AxisColor 均按本条消息范围计算；等值强度和高度都落在 rainbow 红端。
function rvizColors(
  values: Float32Array,
  mode: string,
  style: LayerStyle,
  warnings: string[],
): Colored {
  const isIntensity = mode === 'intensity';
  const bounds = style.auto_bounds
    ? fullRange(values)
    : isIntensity
      ? [style.intensity_min, style.intensity_max]
      : [style.height_min_m, style.height_max_m];
  const lo = isIntensity ? Math.max(-999999, bounds[0]) : bounds[0];
  const hi = isIntensity ? Math.min(999999, bounds[1]) : bounds[1];
  const span = hi - lo || (isIntensity ? 1e20 : 0.001);
  const lowColor = hexToRgb(style.min_color),
    highColor = hexToRgb(style.max_color);
  const sample = (t: number): [number, number, number] => {
    if (!isIntensity || style.rainbow)
      return rvizRainbow(isIntensity && style.invert_rainbow ? t : 1 - t);
    const bounded = Math.min(1, Math.max(0, t));
    return lowColor.map((low, i) => low + bounded * (highColor[i] - low)) as [
      number,
      number,
      number,
    ];
  };
  const colors = new Float32Array(values.length * 3);
  values.forEach((value, i) => colors.set(sample((value - lo) / span), i * 3));
  return {
    colors,
    legend: {
      title: isIntensity ? style.channel_name : `高度 ${style.axis}`,
      min: lo,
      max: hi,
      unit: isIntensity ? '' : 'm',
      css: colorRampCss(sample),
    },
    warnings,
  };
}

// 由顶点与颜色生成 Points；size 为世界坐标下的点大小，alpha 小于 1 时启用透明。
function pointsObject(positions: Float32Array, colors: Float32Array, style: LayerStyle) {
  const object = createCloudObject(positions.length / 3, pointMaterial(style));
  (object.geometry.getAttribute('position').array as Float32Array).set(positions);
  (object.geometry.getAttribute('color').array as Float32Array).set(colors);
  object.geometry.computeBoundingBox();
  object.geometry.computeBoundingSphere();
  setCloudCount(object, positions.length / 3);
  return object;
}

// 解码 PointCloud2 的 xyz 与可选通道，着色后生成点云对象。
export function makeCloud(message: Cloud, style: LayerStyle, transform?: Display['transform']) {
  const { positions, intensity, rgb } = decodeCloudChannels(
    message,
    50000,
    style.channel_name,
    style.color_transformer === 'rviz',
  );
  const colored = colorPoints(positions, intensity, rgb, style, transform);
  return {
    object: pointsObject(positions, colored.colors, style),
    count: positions.length / 3,
    ...colored,
  };
}

// 把 LaserScan 展开为扫描 frame 内的点；只有存在非零强度时才允许按强度着色。
export function makeScan(message: ScanMessage, style: LayerStyle) {
  const { positions, intensity } = decodeScan(message);
  const hasIntensity = intensity.some((v) => v !== 0);
  const colored = colorPoints(positions, hasIntensity ? intensity : undefined, undefined, style);
  return {
    object: pointsObject(positions, colored.colors, style),
    count: positions.length / 3,
    ...colored,
  };
}
