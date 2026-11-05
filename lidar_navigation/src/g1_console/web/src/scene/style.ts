// 图层显示样式：只保存在浏览器本地，改变样式不影响 ROS 数据和导航。

import { shortType } from './layerKinds';

export type ColorBy = 'auto' | 'height' | 'intensity' | 'rgb' | 'distance' | 'flat';

export type LayerStyle = {
  colorBy: ColorBy; // 点云着色方式；auto 优先 rgb，其次 intensity，最后高度。
  color: string; // 单色显示时的颜色，十六进制。
  color_transformer: 'legacy' | 'rviz'; // rviz 使用官方颜色变换规则，legacy 保留旧浏览器样式。
  auto_bounds: boolean; // RViz AxisColor/Intensity 每条消息自动计算全范围。
  channel_name: string; // Intensity 读取的实际 PointField 名称。
  axis: 'x' | 'y' | 'z'; // AxisColor 使用的坐标轴。
  use_fixed_frame: boolean; // AxisColor 使用本帧 TF 后的固定坐标系数值。
  rainbow: boolean; // Intensity 使用 RViz rainbow，关闭时在两端颜色间插值。
  invert_rainbow: boolean; // 反转 Intensity 的 rainbow。
  min_color: string; // 线性强度色带的低端颜色。
  max_color: string; // 线性强度色带的高端颜色。
  intensity_min: number; // 禁用自动范围时的强度下限，单位取决于消息字段。
  intensity_max: number; // 禁用自动范围时的强度上限。
  height_min_m: number; // 全部点云帧共用的高度色标下限，单位 m。
  height_max_m: number; // 高度色标上限，超界高度的颜色截断，坐标值保持原样。
  size: number; // 点或线的显示尺寸，单位 m（点云与扫描点）。
  size_mode: 'pixels' | 'meters'; // 点大小单位；pixels 不随相机距离缩小。
  size_pixels: number; // RViz Points 的实际像素边长，1 到 12，浏览器像素比不扩大点尺寸。
  decay_seconds: number; // 点云历史保留秒数，0 只显示最新帧。
  max_history_points: number; // 当前图层历史点数上限。
  max_history_frames: number; // 当前图层历史消息数上限。
  alpha: number; // 不透明度，0 到 1。
  trail: number; // 里程计尾迹保留的位置数，0 表示关闭。
  labels: boolean; // 是否显示 TF 坐标系名称。
  pose_shape: 'axes' | 'arrow'; // RViz Pose/Odometry 显示几何。
  axes_length: number; // 坐标轴长度，单位 m。
  axes_radius: number; // RViz Axes Radius 属性，实际圆柱半径为该值一半，单位 m。
  shaft_length: number; // 箭杆长度，单位 m。
  shaft_radius: number; // RViz Shaft Radius 属性，实际箭杆半径为该值一半，单位 m。
  head_length: number; // 箭头长度，单位 m。
  head_radius: number; // RViz Head Radius 属性，实际箭头半径为该值一半，单位 m。
  covariance_visible: boolean; // 是否绘制消息携带的位姿协方差。
  covariance_position_color: string; // 位置协方差椭球颜色。
  covariance_position_alpha: number; // 位置协方差不透明度。
  covariance_position_scale: number; // 位置协方差标准差倍数。
  covariance_orientation_color: string; // 姿态协方差颜色。
  covariance_orientation_alpha: number; // 姿态协方差不透明度。
  covariance_orientation_scale: number; // 姿态协方差标准差倍数。
  covariance_orientation_offset: number; // 姿态协方差图形偏移，单位 m。
  covariance_orientation_frame: 'local' | 'fixed'; // 姿态协方差参考方向。
  position_tolerance: number; // Odometry 新标记的位置变化阈值，单位 m。
  angle_tolerance: number; // Odometry 新标记的角度变化阈值，单位 rad。
  tf_display_mode: 'tf' | 'axes'; // tf 使用完整 TF Display；axes 只绘制独立坐标轴。
  tf_frames: string[]; // TF 选中的 frame；空列表表示全部。
  tf_arrows: boolean; // 是否绘制 TF 父子连线箭头。
  tf_axes: boolean; // 是否绘制 TF 坐标轴。
  tf_marker_scale: number; // RViz TF 标记尺寸比例，基准轴长 0.2 m。
  tf_timeout_seconds: number; // tf 模式动态链期限，单位 s；全静态链与 axes 模式不按年龄淡出。
};

const STORAGE_KEY = 'g1.console.layerStyle.v2.';

// 按消息类型给出默认样式；用户调整只覆盖其中被改动的字段。
export function defaultStyle(type: string): LayerStyle {
  const base: LayerStyle = {
    colorBy: 'auto',
    color: '#ffbd59',
    color_transformer: 'legacy',
    auto_bounds: true,
    channel_name: 'intensity',
    axis: 'z',
    use_fixed_frame: true,
    rainbow: true,
    invert_rainbow: false,
    min_color: '#000000',
    max_color: '#ffffff',
    intensity_min: 0,
    intensity_max: 4096,
    height_min_m: -1,
    height_max_m: 3,
    size: 0.045,
    size_mode: 'pixels',
    size_pixels: 3,
    decay_seconds: 1.5,
    max_history_points: 400000,
    max_history_frames: 512,
    alpha: 1,
    trail: 0,
    labels: false,
    pose_shape: 'arrow',
    axes_length: 1,
    axes_radius: 0.1,
    shaft_length: 1,
    shaft_radius: 0.05,
    head_length: 0.3,
    head_radius: 0.1,
    covariance_visible: true,
    covariance_position_color: '#cc33cc',
    covariance_position_alpha: 0.3,
    covariance_position_scale: 1,
    covariance_orientation_color: '#ffff7f',
    covariance_orientation_alpha: 0.5,
    covariance_orientation_scale: 1,
    covariance_orientation_offset: 1,
    covariance_orientation_frame: 'local',
    position_tolerance: 0.1,
    angle_tolerance: 0.1,
    tf_display_mode: 'tf',
    tf_frames: [],
    tf_arrows: true,
    tf_axes: true,
    tf_marker_scale: 1,
    tf_timeout_seconds: 15,
  };
  switch (shortType(type)) {
    case 'LaserScan':
      return { ...base, colorBy: 'flat', color: '#ff8f66', size: 0.06, size_mode: 'meters' };
    case 'OccupancyGrid':
      return { ...base, alpha: 0.92 };
    case 'Odometry':
      return { ...base, color: '#4aa3ff', trail: 0 };
    case 'PoseArray':
      return { ...base, color: '#6bd6a6' };
    case 'PolygonStamped':
      return { ...base, color: '#ffd166' };
    case 'TFMessage':
      return { ...base, labels: true, axes_length: 0.2, axes_radius: 0.02 };
    default:
      return base;
  }
}

export type StyleMap = Record<string, Partial<LayerStyle>>;

// 从 localStorage 读取各图层样式覆盖；数据损坏时回到空表，不影响显示。
export function loadStyles(scope: string): StyleMap {
  try {
    const value = JSON.parse(localStorage.getItem(STORAGE_KEY + scope) || '{}');
    return value && typeof value === 'object' ? value : {};
  } catch {
    return {};
  }
}

// 保存样式覆盖表；存储不可用时静默放弃，样式仍在当前页面内生效。
export function saveStyles(scope: string, styles: StyleMap) {
  try {
    localStorage.setItem(STORAGE_KEY + scope, JSON.stringify(styles));
  } catch {
    /* 隐私模式等场景无法写入本地存储 */
  }
}

// 合并默认样式与用户覆盖，并把数值限制在可渲染范围内。
export function resolveStyle(type: string, override?: Partial<LayerStyle>): LayerStyle {
  const merged = { ...defaultStyle(type), ...override };
  return {
    ...merged,
    tf_display_mode: merged.tf_display_mode === 'axes' ? 'axes' : 'tf',
    size: bounded(merged.size, 0.0001, 0.3, 0.045),
    size_mode: merged.size_mode === 'meters' ? 'meters' : 'pixels',
    size_pixels: bounded(merged.size_pixels, 1, 12, 3),
    decay_seconds: bounded(merged.decay_seconds, 0, 10, 1),
    max_history_points: Math.round(bounded(merged.max_history_points, 1000, 2000000, 400000)),
    max_history_frames: Math.round(bounded(merged.max_history_frames, 1, 2048, 512)),
    height_min_m: bounded(merged.height_min_m, -10000, 9999.5, -1),
    height_max_m: Math.max(
      bounded(merged.height_min_m, -10000, 9999.5, -1) + 0.5,
      bounded(merged.height_max_m, -9999.5, 10000, 3),
    ),
    alpha: bounded(merged.alpha, 0, 1, 1),
    intensity_min: bounded(merged.intensity_min, -999999, 999999, 0),
    intensity_max: bounded(merged.intensity_max, -999999, 999999, 4096),
    trail: Math.min(2000, Math.max(0, Math.round(Number(merged.trail) || 0))),
  };
}

// 保留合法的零值，损坏的本地选项使用默认值。
function bounded(value: number, min: number, max: number, fallback: number) {
  const numeric = Number(value);
  return Number.isFinite(numeric) ? Math.min(max, Math.max(min, numeric)) : fallback;
}
