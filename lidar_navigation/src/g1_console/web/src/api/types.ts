// Web 边界使用的数据类型，与 ROS/HTTP 显示契约对应。

import type { LayerStyle } from '../scene/style';

export type Vector = { x: number; y: number; z: number };

export type Quaternion = Vector & { w: number };

export type Pose = { position: Vector; orientation: Quaternion };

// 目标位置以米表示，yaw 为绕 z 轴的弧度角，frame 为 ROS 坐标系名称。
export type Goal = Vector & { yaw: number; frame: string; yawConfirmed?: boolean };

// 队列路点与状态与 /g1/navigation/queue_state 对应；预览只保留段端点和点数。
export type QueueWaypoint = { id: string; x: number; y: number; z: number; yaw: number };

export type QueueState = {
  session_id: string;
  revision: number;
  generation: number;
  active_id: string;
  completed: boolean;
  reason: string;
  intermediates: QueueWaypoint[];
  final: QueueWaypoint | null;
  previews: { from_id: string; to_id: string; map_revision: number; points: number }[];
};

// 网关随状态包下发的队列摘要；state 为空表示尚未收到队列状态。
export type QueueSummary = {
  service_ready: boolean;
  state: QueueState | null;
  age_seconds: number | null;
};

export type Layer = {
  id: string;
  topic: string;
  type: string;
  label: string;
  encoding?: string;
  stale_seconds?: number;
  default_visible?: boolean; // 缺省为 true；false 的大数据图层需用户手动打开。
  view?: string; // 所属主视图，防止原始、处理后点云与地图混合显示。
  style?: Partial<LayerStyle>; // profile 默认显示样式，用户在本地的选择优先。
};

// 背景与辅助几何来自对应 RViz；动态 frame 的坐标轴通过 TF 图层显示。
export type SceneAppearance = {
  background: string;
  grid: { visible: boolean; color: string; alpha: number; cell_size_m: number; cell_count: number };
  axes: { frame: string; length_m: number; radius_m: number }[];
};

export type DataView = {
  id: string;
  title: string;
  description: string;
  fixed_frame: string;
  scene?: SceneAppearance;
};

export type Config = {
  mode: string;
  profile_id?: string;
  title?: string;
  description?: string;
  views?: DataView[];
  scene?: SceneAppearance;
  fixed_frame: string;
  layers: Layer[];
  goals: {
    enabled: boolean;
    topic: string;
    frame: string;
    consumes_yaw: boolean;
    reason?: string;
    queue?: { enabled: boolean; service: string; state_topic: string; max_intermediates: number };
  };
  advanced_url?: string;
  [key: string]: unknown;
};

export type Display = {
  kind: 'display';
  layer_id?: string;
  topic: string;
  type: string;
  source_type?: string;
  frame: string;
  received_at: number; // 服务器接收消息的单调秒数，不能与浏览器 performance.now 直接相减。
  age_seconds?: number; // 发送信封时相对服务器原接收时刻的年龄，单位 s。
  message: Record<string, any> | null; // 转换或 TF 错误信封允许没有消息体。
  transform?: { translation: Vector; rotation: Quaternion };
  error?: string | null;
  localTime?: number;
  cloud_received_at_ms?: number; // 该源点云首次到达浏览器的单调毫秒数，仅用于显示 Decay。
  cloud_source_id?: string; // 浏览器生成的源样本身份；重连重发仍可 ACK，但不重复积累历史。
  transforms?: { translation: Vector; rotation: Quaternion }[];
  frame_transforms?: any[];
  warnings?: string[];
  marker_lifetime_remaining_seconds?: (number | null)[]; // 与 markers 同索引；null 表示无限寿命。
  rate_hz?: number; // 网关接收频率的滑动平均，单位 Hz；长时间无消息时为 0。
  count?: number; // 网关累计接收条数。
  conversion_rate_hz?: number; // 网关实际完成转换的频率。
  converted_count?: number;
  revision?: number;
  source_sequence?: number;
  stream_sequence?: number; // 本 WS 连接的显示消费确认序号。
  queue_seconds?: number;
  conversion_seconds?: number;
  source_stamp_age_seconds?: number; // 网关 ROS 时钟与源 header.stamp 的差，包含源时钟偏差。
  clock_uncertainty_seconds?: number; // 浏览器校准时钟时最短 RTT 的一半。
  pending_dropped_frames?: number; // 网关转换 FIFO 超限累计淘汰帧数。
  stream_dropped_frames?: number; // 本客户端落后发送历史产生的累计缺帧数。
  stream_source_points?: number; // 当前帧进入客户端传输抽样之前的有效点数。
  stream_sampled_points?: number; // 当前客户端从此帧抽掉的显示点数，原始 ROS 不变。
  stream_bytes_per_second?: number; // 当前客户端的自适应点数据预算，单位 B/s。
  browser_dropped_frames?: number; // 浏览器 RAF 队列超预算累计淘汰帧数。
  browser_receive_hz?: number; // 浏览器过去 1 s 收到的新显示信封数，与 ROS 频率独立。
  browser_receive_count?: number;
  batch?: Display[]; // 同一 RAF 批次内的点云输入，保留各自到达时间和 TF。
};

export type Topic = { name: string; types: string[]; publishers?: number };

// 一次曲线样本：[网关接收 Unix 秒, {字段路径: 数值}]。
export type PlotSample = [number, Record<string, number>];

export type PlotBatch = {
  kind: 'plot';
  topic: string;
  samples: PlotSample[];
  fields?: string[]; // 仅在字段数变化时附带完整字段表。
};

export type PlotTopicInfo = {
  topic: string;
  type: string;
  fields: string[];
  truncated: boolean;
  rate_hz: number;
  count: number;
  age_seconds: number | null;
};

export type TfFrame = {
  frame: string;
  parent: string;
  broadcaster: string;
  rate_hz: number | null;
  static: boolean;
  age_seconds: number | null;
};
