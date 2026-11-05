// ROS 显示解码：按原点云布局取值、解释地图编码并计算目标朝向。

import type { Goal, Pose, Vector } from '../api/types';
type Field = { name: string; offset: number; datatype: number; count: number };

export type Cloud = {
  data: string | number[] | Uint8Array<ArrayBuffer>;
  fields: Field[];
  width: number;
  height: number;
  point_step: number;
  row_step: number;
  is_bigendian: boolean;
};

// 把 base64 字符串或数字数组还原为 Uint8Array，供后续 DataView 按原字节读取。
export function bytesFrom(data: string | number[] | Uint8Array<ArrayBuffer>) {
  if (data instanceof Uint8Array) return data;
  return typeof data === 'string'
    ? Uint8Array.from(atob(data), (c) => c.charCodeAt(0))
    : Uint8Array.from(data);
}
const sizes: Record<number, number> = { 1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8 };
// 按 ROS PointField datatype 选择有符号/无符号整数或浮点读取器，多字节值使用消息端序。
function read(view: DataView, offset: number, type: number, little: boolean): number {
  switch (type) {
    case 1:
      return view.getInt8(offset);
    case 2:
      return view.getUint8(offset);
    case 3:
      return view.getInt16(offset, little);
    case 4:
      return view.getUint16(offset, little);
    case 5:
      return view.getInt32(offset, little);
    case 6:
      return view.getUint32(offset, little);
    case 7:
      return view.getFloat32(offset, little);
    case 8:
      return view.getFloat64(offset, little);
    default:
      throw new Error('不支持的 PointField 数据类型');
  }
}

export type CloudChannels = {
  positions: Float32Array; // 连续 xyz，只含有限点。
  intensity?: Float32Array; // 与点一一对应；点云含 intensity 或 i 字段时给出。
  rgb?: Float32Array; // 每点三个 0 到 1 的分量；点云含 rgb 或 rgba 字段时给出。
};

// 检查 xyz 字段及行布局，按点数预算抽样，返回只含有限 xyz 的连续 Float32Array。
export function decodeCloud(cloud: Cloud, budget = 50000): Float32Array {
  return decodeCloudChannels(cloud, budget).positions;
}

// 在 decodeCloud 基础上同时读取可选的 intensity 与打包 rgb 通道，三者共用同一组点索引。
export function decodeCloudChannels(
  cloud: Cloud,
  budget = 50000,
  channelName = 'intensity',
  rviz = false,
): CloudChannels {
  const fields = ['x', 'y', 'z'].map((name) => cloud.fields.find((f) => f.name === name));
  if (
    fields.some(
      (f) =>
        !f || !sizes[f.datatype] || f.offset < 0 || f.offset + sizes[f.datatype] > cloud.point_step,
    )
  )
    throw new Error('点云 xyz 字段缺失或偏移越界');
  if (
    !Number.isInteger(cloud.width) ||
    !Number.isInteger(cloud.height) ||
    cloud.width < 0 ||
    cloud.height < 0 ||
    cloud.point_step < 1 ||
    cloud.row_step < cloud.width * cloud.point_step
  )
    throw new Error('点云步长非法');
  const bytes = bytesFrom(cloud.data);
  if (bytes.length < cloud.height * cloud.row_step) throw new Error('点云字节数不足');
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  // 总点数除以预算后向上取整作为点索引步长，抽样数量因此不会超过预算。
  const step = Math.max(1, Math.ceil((cloud.width * cloud.height) / budget));
  const total = Math.ceil((cloud.width * cloud.height) / step);
  const little = !cloud.is_bigendian;
  // 可选通道只在字段存在且偏移合法时读取；rgb 以 uint32 位模式解析，与字段声明的数据类型无关。
  const intensityField =
    cloud.fields.find((f) => f.name === channelName) ??
    (channelName === 'intensity'
      ? cloud.fields.find((f) => f.name === (rviz ? 'intensities' : 'i'))
      : undefined);
  const rgbField = cloud.fields.find((f) => f.name === 'rgb' || f.name === 'rgba');
  const intensityOk =
    !!intensityField &&
    !!sizes[intensityField.datatype] &&
    intensityField.offset >= 0 &&
    intensityField.offset + sizes[intensityField.datatype] <= cloud.point_step;
  const rgbOk = !!rgbField && rgbField.offset >= 0 && rgbField.offset + 4 <= cloud.point_step;
  const positions = new Float32Array(total * 3);
  const intensity = intensityOk ? new Float32Array(total) : undefined;
  const rgb = rgbOk ? new Float32Array(total * 3) : undefined;
  let count = 0;
  for (let i = 0; i < cloud.width * cloud.height; i += step) {
    // 点索引先拆成行列，行用 row_step、列用 point_step 定位，以跳过每行末尾 padding。
    const offset =
      Math.floor(i / cloud.width) * cloud.row_step + (i % cloud.width) * cloud.point_step;
    // 字段可位于点内任意偏移；消息标记大端时将 DataView 的 littleEndian 参数设为 false。
    const x = read(view, offset + fields[0]!.offset, fields[0]!.datatype, little),
      y = read(view, offset + fields[1]!.offset, fields[1]!.datatype, little),
      z = read(view, offset + fields[2]!.offset, fields[2]!.datatype, little);
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
    positions.set([x, y, z], count * 3);
    if (intensity) {
      const value = read(view, offset + intensityField!.offset, intensityField!.datatype, little);
      intensity[count] = Number.isFinite(value) ? value : 0;
    }
    if (rgb) {
      const bits = view.getUint32(offset + rgbField!.offset, little);
      rgb.set(
        [((bits >> 16) & 255) / 255, ((bits >> 8) & 255) / 255, (bits & 255) / 255],
        count * 3,
      );
    }
    count++;
  }
  return {
    positions: positions.slice(0, count * 3),
    intensity: intensity?.slice(0, count),
    rgb: rgb?.slice(0, count * 3),
  };
}

export type ScanMessage = {
  angle_min: number;
  angle_increment: number;
  range_min: number;
  range_max: number;
  ranges: (number | null)[];
  intensities?: (number | null)[];
};

// 把 LaserScan 的极坐标转为扫描 frame 下 z=0 的 xyz；null、范围外和非有限值的射线被跳过。
export function decodeScan(scan: ScanMessage): {
  positions: Float32Array;
  intensity: Float32Array;
} {
  const positions = new Float32Array(scan.ranges.length * 3);
  const intensity = new Float32Array(scan.ranges.length);
  let count = 0;
  scan.ranges.forEach((range, index) => {
    if (
      range === null ||
      !Number.isFinite(range) ||
      range < scan.range_min ||
      range > scan.range_max
    )
      return;
    const angle = scan.angle_min + index * scan.angle_increment;
    positions.set([range * Math.cos(angle), range * Math.sin(angle), 0], count * 3);
    intensity[count] = scan.intensities?.[index] ?? 0;
    count++;
  });
  return { positions: positions.slice(0, count * 3), intensity: intensity.slice(0, count) };
}

// 将每个占据值映射为 RGBA 像素；map/esdf/standard 均使用 RViz 的 map palette。
export function mapPixels(values: number[], encoding = 'standard'): Uint8Array {
  const pixels = new Uint8Array(values.length * 4);
  // 旧二值地图的 0 表示占据、-1/255 表示空闲；标准地图负值为未知，0..100 由浅到深。
  values.forEach((value, i) => {
    let rgb: number[];
    if (encoding === 'bpx_legacy_binary')
      rgb =
        value === 0
          ? [52, 71, 89]
          : value === -1 || value === 255
            ? [201, 218, 225]
            : [120, 135, 149];
    else {
      const index = value & 255;
      if (index <= 100) {
        const gray = 255 - Math.floor((255 * index) / 100);
        rgb = [gray, gray, gray];
      } else if (index <= 127) rgb = [0, 255, 0];
      else if (index < 255) rgb = [255, Math.floor((255 * (index - 128)) / 126), 0];
      else rgb = [112, 137, 134];
    }
    // palette alpha 与图层 alpha 分开，RViz map 的所有格子使用完整 palette alpha。
    pixels.set([...rgb.map((v) => Math.max(0, Math.min(255, v))), 255], i * 4);
  });
  return pixels;
}

// 拖动超过5 cm明确设置yaw；短点击保留未确认草稿，发布前需设置朝向。
export function goalFromDrag(start: Vector, end: Vector, frame: string): Goal {
  const dx = end.x - start.x,
    dy = end.y - start.y;
  const directed = Math.hypot(dx, dy) > 0.05;
  return { ...start, yaw: directed ? Math.atan2(dy, dx) : 0, frame, yawConfirmed: directed };
}

// 兼容 Odometry 的 pose.pose 与 PoseStamped 的 pose，返回可直接绘制的位姿对象。
export function poseOf(message: any): Pose | undefined {
  return message.pose?.pose ?? message.pose;
}
