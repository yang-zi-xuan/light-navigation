// 浏览器批次输入有界保存与独立频率统计。
import { describe, expect, it } from 'vitest';
import type { Display } from './types';
import { DisplayBuffer } from './displayBuffer';
import { FrameRate } from './frameRate';

const display = (points = 1): Display => ({
  kind: 'display',
  layer_id: 'cloud',
  topic: '/cloud',
  type: 'sensor_msgs/msg/PointCloud2',
  frame: 'lidar',
  received_at: 0,
  message: { width: points, height: 1 },
});

describe('display input batches', () => {
  it('preserves null-body conversion and TF errors and recovers within one batch', () => {
    const buffer = new DisplayBuffer();
    for (const type of ['sensor_msgs/msg/PointCloud2', 'tf2_msgs/msg/TFMessage']) {
      buffer.ingest({ ...display(), type, message: null, error: '缺少 map 到 lidar 的 TF' }, 10);
      const result = buffer.flush().get('cloud')!;
      expect(result.message).toBeNull();
      expect(result.error).toBe('缺少 map 到 lidar 的 TF');
      buffer.consume(new Map([['cloud', result]]));
    }
    buffer.ingest({ ...display(), message: null, error: '点云字节数不足' }, 20);
    buffer.ingest(display(), 30);
    const recovered = buffer.flush().get('cloud')!;
    expect(recovered.error).toBeUndefined();
    expect(recovered.batch).toHaveLength(2);
    expect(recovered.batch![0].error).toBe('点云字节数不足');
  });
  it('preserves all point cloud frames in a RAF batch with their own arrival times', () => {
    const buffer = new DisplayBuffer();
    buffer.ingest(display(), 10);
    buffer.ingest(display(), 20);
    const result = buffer.flush().get('cloud')!;
    expect(result.batch!.map((item) => item.localTime)).toEqual([10, 20]);
    expect(result.browser_receive_count).toBe(2);
    buffer.consume(new Map([['cloud', result]]));
    expect(buffer.flush().size).toBe(0);
  });

  it('preserves valid frames on both sides of an error before React commits the batch', () => {
    const buffer = new DisplayBuffer();
    buffer.ingest({ ...display(), stream_sequence: 7 }, 10);
    buffer.ingest({ ...display(), stream_sequence: 7, message: null, error: 'TF missing' }, 20);
    buffer.ingest({ ...display(), stream_sequence: 7 }, 30);
    const result = buffer.flush();
    expect(result.get('cloud')!.batch!.map((frame) => frame.localTime)).toEqual([10, 20, 30]);
    expect(buffer.consume(result)).toBe(7);
    expect(buffer.flush().size).toBe(0);
  });

  it('bounds pending frames and point budgets and clears reconnect statistics', () => {
    const buffer = new DisplayBuffer();
    for (let i = 0; i < 300; i++) buffer.ingest(display(10000), i);
    const capped = buffer.flush().get('cloud')!;
    expect(capped.batch).toHaveLength(200);
    expect(capped.browser_dropped_frames).toBe(100);
    for (let i = 0; i < 600; i++) buffer.ingest(display(), i);
    expect(buffer.flush().get('cloud')!.batch).toHaveLength(512);
    buffer.clear();
    buffer.ingest(display(), 3000);
    expect(buffer.flush().get('cloud')!.browser_receive_count).toBe(1);
  });

  it('rejects repeated revisions without altering receive counters', () => {
    const buffer = new DisplayBuffer();
    buffer.ingest({ ...display(), revision: 2 }, 10);
    buffer.ingest({ ...display(), revision: 2 }, 20);
    buffer.ingest({ ...display(), revision: 1 }, 30);
    expect(buffer.flush().get('cloud')!.browser_receive_count).toBe(1);
  });

  it('retains uncommitted batches across RAF updates and acknowledges only committed frames', () => {
    const buffer = new DisplayBuffer();
    buffer.ingest({ ...display(), stream_sequence: 1 }, 10);
    const first = buffer.flush();
    buffer.ingest({ ...display(), stream_sequence: 2 }, 20);
    const second = buffer.flush();
    expect(first.get('cloud')!.batch).toHaveLength(1);
    expect(second.get('cloud')!.batch).toHaveLength(2);
    expect(buffer.consume(first)).toBe(1);
    expect(buffer.flush().get('cloud')!.batch).toHaveLength(1);
    expect(buffer.consume(second)).toBe(2);
    expect(buffer.flush().size).toBe(0);
  });

  it('preserves receive counters on reconnect and ignores acknowledgements from the old connection', () => {
    const buffer = new DisplayBuffer();
    buffer.ingest({ ...display(), revision: 100, stream_sequence: 100 }, 10);
    const old = buffer.flush();
    buffer.clear(false);
    buffer.ingest({ ...display(), revision: 1, stream_sequence: 1 }, 20);
    expect(buffer.consume(old)).toBe(0);
    const current = buffer.flush();
    expect(current.get('cloud')!.browser_receive_count).toBe(2);
    expect(buffer.consume(current)).toBe(1);
  });

  it('counts browser events independently and decays to zero when input stops', () => {
    const rate = new FrameRate();
    rate.mark(0);
    rate.mark(500);
    expect(rate.hz(999)).toBe(2);
    expect(rate.hz(1000)).toBe(1);
    expect(rate.hz(1500)).toBe(0);
    expect(rate.count).toBe(2);
  });

  it('accepts a new source after revision reset and clears arrival identities on source reset', () => {
    const buffer = new DisplayBuffer();
    const before = { ...display(), received_at: 100, source_sequence: 100, revision: 100 };
    buffer.ingest(before, 1000);
    buffer.clear(false);
    const after = { ...display(), received_at: 1, source_sequence: 1, revision: 1 };
    buffer.ingest(after, 2000);
    expect(buffer.flush().get('cloud')!.cloud_received_at_ms).toBe(2000);
    buffer.clear();
    buffer.ingest(after, 3000);
    expect(buffer.flush().get('cloud')!.cloud_received_at_ms).toBe(3000);
  });
});
