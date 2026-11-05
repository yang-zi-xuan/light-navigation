// 点云历史的时间、独立 TF、预算和 GPU 缓冲复用回归。
import { describe, expect, it, vi } from 'vitest';
import * as THREE from 'three';
import type { Display } from '../api/types';
import { CloudHistory } from './cloudHistory';
import { resolveStyle } from './style';
import { DisplayBuffer } from '../api/displayBuffer';
import { displayAge } from '../api/displayAge';

const style = () =>
  resolveStyle('PointCloud2', { colorBy: 'flat', color: '#42fff0', decay_seconds: 1 });
function frame(arrived: number, x = 0, count = 3): Display {
  const bytes = new Uint8Array(count * 12);
  const view = new DataView(bytes.buffer);
  for (let i = 0; i < count; i++) view.setFloat32(i * 12, i + 1, true);
  return {
    kind: 'display',
    topic: '/cloud',
    type: 'sensor_msgs/msg/PointCloud2',
    frame: 'lidar',
    received_at: arrived / 1000,
    localTime: arrived,
    message: {
      width: count,
      height: 1,
      point_step: 12,
      row_step: count * 12,
      is_bigendian: false,
      fields: ['x', 'y', 'z'].map((name, index) => ({
        name,
        offset: index * 4,
        datatype: 7,
        count: 1,
      })),
      data: [...bytes],
    },
    transform: { translation: { x, y: 0, z: 0 }, rotation: { x: 0, y: 0, z: 0, w: 1 } },
  };
}

describe('cloud frame history', () => {
  it('clears the last projected obstacle snapshot on a valid empty observation', () => {
    const history = new CloudHistory({ ...style(), decay_seconds: 0, max_history_frames: 1 });
    history.push(frame(0), 0);
    expect(history.info(0).count).toBe(3);
    expect(history.push(frame(100, 0, 0), 100)).toBe(true);
    expect(history.info(100)).toMatchObject({ count: 0, history_frames: 1, scene_count: 2 });
    history.dispose();
  });

  it('reports bad frames independently and consumes valid frames later in the same batch', () => {
    const history = new CloudHistory(style());
    history.push(frame(100, 2), 100);
    const retained = history.group.children[0] as THREE.Points;
    const disposeGeometry = vi.spyOn(retained.geometry, 'dispose');
    const malformed = frame(300);
    malformed.message!.data = [];
    const errors = history.pushBatch(
      [
        { ...frame(200), message: null, error: 'lidar -> map: TF unavailable' },
        malformed,
        frame(400, 4),
      ],
      400,
    );
    expect(errors).toEqual(['lidar -> map: TF unavailable', '点云字节数不足']);
    expect(history.group.children).toHaveLength(2);
    expect(history.group.children[0]).toBe(retained);
    expect(disposeGeometry).not.toHaveBeenCalled();
    expect(history.info(400)).toMatchObject({
      count: 6,
      scene_count: 2,
      history_span_seconds: 0.3,
    });
    history.dispose();
  });

  it('keeps the original expiry while an error-only batch arrives', () => {
    const history = new CloudHistory(style());
    history.push(frame(100), 100);
    expect(history.pushBatch([{ ...frame(600), transform: undefined }], 600)).toEqual([
      '缺少到固定坐标系的 TF',
    ]);
    expect(history.info(600)).toMatchObject({ count: 3, history_frames: 1, scene_count: 1 });
    history.pushBatch([{ ...frame(1100), message: null, error: '点云转换失败' }], 1100);
    expect(history.info(1100)).toMatchObject({ count: 0, history_frames: 0, scene_count: 1 });
    history.dispose();
  });

  it('preserves the latest valid zero-decay frame until a valid replacement arrives', () => {
    const history = new CloudHistory({ ...style(), decay_seconds: 0 });
    history.push(frame(0, 3), 0);
    const retained = history.group.children[0];
    const errors = history.pushBatch([{ ...frame(100), message: null, error: '错误帧' }], 100);
    expect(errors).toEqual(['错误帧']);
    expect(history.group.children[0]).toBe(retained);
    expect(history.info(100)).toMatchObject({ count: 3, history_frames: 1, scene_count: 1 });
    expect(history.pushBatch([frame(200, 7)], 200)).toEqual([]);
    expect(history.info(200)).toMatchObject({ count: 3, history_frames: 1, scene_count: 2 });
    expect(history.group.children[0].position.x).toBe(7);
    history.dispose();
  });

  it('retains 100 Hz input and starts display decay at browser arrival independently of source age', () => {
    const history = new CloudHistory(resolveStyle('PointCloud2'));
    for (let i = 0; i < 150; i++) history.push(frame(i * 10), i * 10);
    expect(history.info(1490)).toMatchObject({ history_frames: 150, history_span_seconds: 1.49 });
    const delayed = { ...frame(1500), age_seconds: 6 };
    expect(history.push(delayed, 1500)).toBe(true);
    expect(displayAge(delayed, 1500)).toBe(6);
    history.expire(3000);
    expect(history.info(3000).count).toBe(0);
    history.dispose();
  });

  it('keeps delayed input visible for its local decay and preserves ACK without replaying cached clouds', () => {
    const buffer = new DisplayBuffer();
    const history = new CloudHistory({ ...style(), decay_seconds: 0.5 });
    const delayed = {
      ...frame(100, 5),
      layer_id: 'cloud',
      revision: 7,
      source_sequence: 42,
      stream_sequence: 7,
      age_seconds: 0.987,
    };
    buffer.ingest(delayed, 1000);
    const first = buffer.flush();
    history.pushBatch(first.get('cloud')!.batch!, 1000);
    expect(history.info(1000)).toMatchObject({ count: 3, history_frames: 1 });
    expect(displayAge(first.get('cloud'), 1000)).toBe(0.987);
    expect(buffer.consume(first)).toBe(7);

    buffer.clear(false);
    buffer.ingest({ ...delayed, stream_sequence: 1, age_seconds: 1.187 }, 1200);
    const replay = buffer.flush();
    history.pushBatch(replay.get('cloud')!.batch!, 1200);
    expect(buffer.consume(replay)).toBe(1);
    expect(history.info(1200)).toMatchObject({ count: 3, history_frames: 1, scene_count: 1 });
    expect(replay.get('cloud')!.cloud_received_at_ms).toBe(1000);
    expect(replay.get('cloud')!.localTime).toBe(1200);
    expect(displayAge(replay.get('cloud'), 1200)).toBe(1.187);

    history.setStyle({ ...style(), decay_seconds: 0.5, size_mode: 'meters', alpha: 0.5 }, 1300);
    history.expire(1500);
    expect(history.info(1500).count).toBe(0);
    buffer.clear(false);
    buffer.ingest({ ...delayed, stream_sequence: 1, age_seconds: 1.987 }, 2000);
    const expired = buffer.flush();
    history.pushBatch(expired.get('cloud')!.batch!, 2000);
    expect(history.info(2000).count).toBe(0);
    // 回切视图会创建新历史对象，原样本的显示寿命仍保持不变。
    const returned = new CloudHistory({ ...style(), decay_seconds: 0.5 });
    returned.pushBatch(expired.get('cloud')!.batch!, 2000);
    expect(returned.info(2000).count).toBe(0);
    expect(buffer.consume(expired)).toBe(1);
    returned.dispose();
    history.dispose();
  });

  it('uses one height legend and identical colors for equal heights across frames', () => {
    const history = new CloudHistory(resolveStyle('PointCloud2', { colorBy: 'height' }));
    const first = frame(0, 0, 2);
    const second = frame(10, 0, 2);
    const writeZ = (data: Display, a: number, b: number) => {
      const bytes = new Uint8Array(data.message!.data);
      const view = new DataView(bytes.buffer);
      view.setFloat32(8, a, true);
      view.setFloat32(20, b, true);
      data.message!.data = [...bytes];
    };
    writeZ(first, 1, 2);
    writeZ(second, 1, 100);
    history.push(first, 0);
    history.push(second, 10);
    const colors = history.group.children.map((child) => [
      ...(child as THREE.Points).geometry.getAttribute('color').array.slice(0, 3),
    ]);
    expect(colors[0]).toEqual(colors[1]);
    expect(history.info(10).legend).toMatchObject({ min: -1, max: 3 });
    history.dispose();
  });
  it('keeps each frame transform frozen and expires without another input', () => {
    const history = new CloudHistory(style());
    const first = frame(100, 2);
    history.push(first, 100);
    history.push(frame(600, 20), 600);
    first.transform!.translation.x = 999;
    history.group.updateMatrixWorld(true);
    const world = history.group.children.map(
      (child) => child.localToWorld(new THREE.Vector3(1, 0, 0)).x,
    );
    expect(world).toEqual([3, 21]);
    expect(history.info(600)).toMatchObject({ count: 6, history_frames: 2, scene_rate_hz: 2 });
    expect(history.expire(1100)).toBe(true);
    expect(history.info(1100).history_frames).toBe(1);
    history.expire(1600);
    expect(history.info(1600)).toMatchObject({ count: 0, history_frames: 0, scene_rate_hz: 0 });
    history.dispose();
  });

  it('bounds frames and total points by removing oldest frames', () => {
    const history = new CloudHistory({ ...style(), max_history_points: 7, max_history_frames: 2 });
    for (let i = 0; i < 30; i++) history.push(frame(i, i), i);
    expect(history.info(30)).toMatchObject({ count: 6, history_frames: 2, scene_count: 30 });
    expect(history.group.children.map((child) => child.position.x)).toEqual([28, 29]);
    history.setStyle({ ...style(), max_history_points: 3, max_history_frames: 1 }, 30);
    expect(history.info(30)).toMatchObject({ count: 3, history_frames: 1 });
    history.dispose();
  });

  it('keeps latest only at zero decay and reuses geometry and shared material', () => {
    const history = new CloudHistory({ ...style(), decay_seconds: 0 });
    history.push(frame(0), 0);
    const first = history.group.children[0] as THREE.Points;
    history.push(frame(100, 7), 100);
    const second = history.group.children[0] as THREE.Points;
    expect(second.geometry).toBe(first.geometry);
    expect(second.material).toBe(first.material);
    expect((second.material as THREE.PointsMaterial).sizeAttenuation).toBe(false);
    expect((second.material as THREE.PointsMaterial).size).toBe(3);
    history.expire(100000);
    expect(history.info(100000)).toMatchObject({ count: 3, history_frames: 1 });
    const disposeGeometry = vi.spyOn(second.geometry, 'dispose');
    const disposeMaterial = vi.spyOn(second.material as THREE.PointsMaterial, 'dispose');
    history.dispose();
    expect(disposeGeometry).toHaveBeenCalledOnce();
    expect(disposeMaterial).toHaveBeenCalledOnce();
  });

  it('does not resubmit cached inputs or revive expired frames on source switch', () => {
    const history = new CloudHistory(style());
    const data = { ...frame(10), browser_receive_count: 1 };
    history.push(data, 10);
    expect(history.push(data, 20)).toBe(false);
    expect(history.push({ ...frame(0), browser_receive_count: 2 }, 2000)).toBe(false);
    expect(history.info(2000)).toMatchObject({ count: 0, scene_count: 1 });
    history.dispose();
  });

  it('retains points and TF when changing point size units', () => {
    const history = new CloudHistory(style());
    history.push(frame(0, 5), 0);
    const oldObject = history.group.children[0] as THREE.Points;
    history.setStyle({ ...style(), color: '#ffffff', size_mode: 'meters', size: 0.1 }, 50);
    const object = history.group.children[0] as THREE.Mesh;
    expect(object).toBeInstanceOf(THREE.Mesh);
    expect(object.geometry).not.toBe(oldObject.geometry);
    expect(object.position.x).toBe(5);
    expect([...object.geometry.getAttribute('color').array.slice(0, 3)]).toEqual([1, 1, 1]);
    expect((object.material as THREE.ShaderMaterial).uniforms.pointSize.value).toBe(0.1);
    expect(history.info(50)).toMatchObject({ count: 3, history_frames: 1 });
    history.dispose();
  });

  it('keeps history through repeated size and alpha edits and preserves the original expiry', () => {
    const originalStyle = { ...style(), decay_seconds: 1.5 };
    const history = new CloudHistory(originalStyle);
    history.push(frame(0, 5), 0);
    for (let i = 0; i < 30; i++) {
      history.setStyle(
        {
          ...originalStyle,
          size_mode: i % 2 ? 'pixels' : 'meters',
          size_pixels: (i % 3) + 2,
          size: 0.01 + i * 0.003,
          alpha: (i % 4) / 3,
        },
        100,
      );
      expect(history.info(100)).toMatchObject({ count: 3, history_frames: 1, scene_count: 1 });
      expect(history.group.children[0].position.x).toBe(5);
    }
    history.expire(1499);
    expect(history.info(1499).count).toBe(3);
    history.expire(1500);
    expect(history.info(1500).count).toBe(0);
    history.dispose();
  });
});
