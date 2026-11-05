// 每个点云层的有界历史。各帧冻结自己的 TF，以浏览器单调到达时间控制遗忘。
import * as THREE from 'three';
import type { Display } from '../api/types';
import { FrameRate } from '../api/frameRate';
import { decodeCloudChannels, type Cloud, type CloudChannels } from './decode';
import { colorPoints, type Colored } from './cloudObjects';
import {
  createCloudObject,
  pointMaterial,
  setCloudCount,
  updatePointMaterial,
  usesFlatSquares,
  type CloudMaterial,
  type CloudObject,
} from './cloudGeometry';
import type { LayerStyle } from './style';

type HistoryFrame = {
  object: CloudObject;
  channels: CloudChannels;
  arrived: number;
  count: number;
  colored: Colored;
};

export class CloudHistory {
  readonly group = new THREE.Group();
  private frames: HistoryFrame[] = [];
  private spare?: CloudObject;
  private material: CloudMaterial;
  private points = 0;
  private submitted = new FrameRate();
  private lastClientCount = 0;
  private lastSourceId?: string;
  private budgetCutUntil = 0;

  constructor(private style: LayerStyle) {
    this.material = pointMaterial(style);
  }

  // 逐帧消费批次，坏帧报告原因并跳过，后续有效帧和已有历史继续使用原始时间。
  pushBatch(frames: Display[], now: number) {
    this.expire(now);
    const errors = new Set<string>();
    for (const frame of frames) {
      try {
        this.push(frame, now);
      } catch (error) {
        errors.add((error as Error).message);
      }
    }
    return [...errors];
  }

  // 同一材质持续使用；只在着色规则变化时重新生成历史帧的顶点颜色。
  setStyle(style: LayerStyle, now: number) {
    const recolor =
      style.colorBy !== this.style.colorBy ||
      style.color !== this.style.color ||
      style.height_min_m !== this.style.height_min_m ||
      style.height_max_m !== this.style.height_max_m ||
      style.color_transformer !== this.style.color_transformer ||
      style.auto_bounds !== this.style.auto_bounds ||
      style.axis !== this.style.axis ||
      style.use_fixed_frame !== this.style.use_fixed_frame ||
      style.rainbow !== this.style.rainbow ||
      style.invert_rainbow !== this.style.invert_rainbow ||
      style.min_color !== this.style.min_color ||
      style.max_color !== this.style.max_color ||
      style.intensity_min !== this.style.intensity_min ||
      style.intensity_max !== this.style.intensity_max;
    const shapeChanged = usesFlatSquares(style) !== usesFlatSquares(this.style);
    this.style = style;
    this.expire(now);
    if (shapeChanged) this.rebuildGeometry();
    updatePointMaterial(this.material, style);
    if (recolor)
      for (const frame of this.frames) {
        frame.colored = this.colors(frame.channels, {
          translation: frame.object.position,
          rotation: frame.object.quaternion,
        });
        this.writeColors(frame.object, frame.colored.colors);
      }
  }

  // 每个收到的消息独立上传，不把多个历史帧套到最近一条 TF 上。
  push(data: Display, now: number) {
    if (data.browser_receive_count !== undefined) {
      if (data.browser_receive_count <= this.lastClientCount) return false;
      this.lastClientCount = data.browser_receive_count;
    }
    if (data.error) throw new Error(data.error);
    if (!data.message) throw new Error('缺少点云消息体');
    if (!data.transform) throw new Error('缺少到固定坐标系的 TF');
    if (data.cloud_source_id !== undefined && data.cloud_source_id === this.lastSourceId)
      return false;
    // RViz 从显示端接收时刻计算 Decay。原始数据年龄独立显示，重发与样式修改不续期。
    const arrived = data.cloud_received_at_ms ?? data.localTime ?? now;
    this.expire(now);
    if (this.style.decay_seconds > 0 && arrived <= now - this.style.decay_seconds * 1000)
      return false;
    const decoded = decodeCloudChannels(
      data.message as Cloud,
      Math.min(50000, this.style.max_history_points),
      this.style.channel_name,
      this.style.color_transformer === 'rviz',
    );
    this.lastSourceId = data.cloud_source_id;
    const count = decoded.positions.length / 3;
    // 先移除最旧帧再取得复用槽，使稳定速率下的 GPU 分配保持稳定。
    while (
      this.frames.length &&
      (this.style.decay_seconds === 0 ||
        this.frames.length >= this.style.max_history_frames ||
        this.points + count > this.style.max_history_points)
    ) {
      if (this.style.decay_seconds > 0)
        this.budgetCutUntil = this.frames[0].arrived + this.style.decay_seconds * 1000;
      this.removeOldest();
    }
    const object = this.takePoints(count);
    const position = object.geometry.getAttribute('position') as THREE.BufferAttribute;
    (position.array as Float32Array).set(decoded.positions);
    position.needsUpdate = true;
    setCloudCount(object, count);
    object.geometry.boundingBox = null;
    // 只对有效顶点求包围球，避免复用大缓冲后的旧尾部影响相机和剔除。
    const channels = {
      ...decoded,
      positions: (position.array as Float32Array).subarray(0, count * 3),
    };
    const colored = this.colors(channels, data.transform);
    this.writeColors(object, colored.colors);
    object.geometry.boundingSphere = new THREE.Sphere();
    if (count) {
      const box = new THREE.Box3().setFromArray(channels.positions);
      object.geometry.boundingBox = box;
      box.getBoundingSphere(object.geometry.boundingSphere);
    }
    object.position.copy(data.transform.translation);
    object.quaternion.copy(data.transform.rotation);
    this.frames.push({ object, channels, arrived, count, colored });
    this.points += count;
    this.group.add(object);
    this.submitted.mark(now);
    return true;
  }

  // 动画循环即使没有新输入也调用此方法；0 秒模式保留最新一帧。
  expire(now: number) {
    let changed = false;
    while (
      this.frames.length &&
      ((this.style.decay_seconds > 0 &&
        this.frames[0].arrived <= now - this.style.decay_seconds * 1000) ||
        this.frames.length > (this.style.decay_seconds === 0 ? 1 : this.style.max_history_frames) ||
        this.points > this.style.max_history_points)
    ) {
      this.removeOldest();
      changed = true;
    }
    return changed;
  }

  info(now: number) {
    const newest = this.frames[this.frames.length - 1];
    return {
      count: this.points,
      history_frames: this.frames.length,
      history_span_seconds:
        this.frames.length > 1 ? (newest!.arrived - this.frames[0].arrived) / 1000 : 0,
      latest_frame_points: newest?.count ?? 0,
      history_point_limit: this.style.max_history_points,
      history_frame_limit: this.style.max_history_frames,
      scene_rate_hz: this.submitted.hz(now),
      scene_count: this.submitted.count,
      legend: newest?.colored.legend,
      warnings: [
        ...(newest?.colored.warnings ?? []),
        ...(now < this.budgetCutUntil ? ['历史已受帧数或点数上限截断，可调高历史预算'] : []),
      ],
    };
  }

  // 从场景移除后释放活跃帧、唯一复用槽和共享材质，避免隐藏层保留 GPU 缓冲。
  dispose() {
    for (const frame of this.frames) frame.object.geometry.dispose();
    this.frames = [];
    this.points = 0;
    this.group.clear();
    this.spare?.geometry.dispose();
    this.spare = undefined;
    this.material.dispose();
  }

  private colors(channels: CloudChannels, transform?: Display['transform']) {
    return colorPoints(channels.positions, channels.intensity, channels.rgb, this.style, transform);
  }

  private writeColors(object: CloudObject, colors: Float32Array) {
    const attribute = object.geometry.getAttribute('color') as THREE.BufferAttribute;
    (attribute.array as Float32Array).set(colors);
    attribute.needsUpdate = true;
  }

  private takePoints(count: number) {
    const spare = this.spare;
    this.spare = undefined;
    if (spare && spare.geometry.getAttribute('position').count >= count) return spare;
    spare?.geometry.dispose();
    return createCloudObject(count, this.material);
  }

  // 仅在 Points/Flat Squares 切换时替换几何，时间、点数据及每帧 TF 原样保留。
  private rebuildGeometry() {
    const previousMaterial = this.material;
    this.material = pointMaterial(this.style);
    this.spare?.geometry.dispose();
    this.spare = undefined;
    for (const frame of this.frames) {
      const previous = frame.object;
      const object = createCloudObject(frame.count, this.material);
      const positions = object.geometry.getAttribute('position').array as Float32Array;
      positions.set(frame.channels.positions);
      this.writeColors(object, frame.colored.colors);
      object.geometry.boundingBox = previous.geometry.boundingBox?.clone() ?? null;
      object.geometry.boundingSphere = previous.geometry.boundingSphere?.clone() ?? null;
      object.position.copy(previous.position);
      object.quaternion.copy(previous.quaternion);
      frame.channels.positions = positions;
      frame.object = object;
      this.group.remove(previous);
      this.group.add(object);
      previous.geometry.dispose();
    }
    previousMaterial.dispose();
  }

  private removeOldest() {
    const frame = this.frames.shift()!;
    this.points -= frame.count;
    this.group.remove(frame.object);
    // 只保留一个空槽，额外缓冲的内存上限为单帧预算。
    this.spare?.geometry.dispose();
    this.spare = frame.object;
  }
}
