import { expect, it } from 'vitest';
import { decodeStreamPacket } from './streamPacket';
import { decodeCloud } from '../scene/decode';
import { zlibSync } from 'fflate';

it('restores compressed map cells losslessly as a signed typed array', () => {
  const cells = new Int8Array([0, 100, -1, 50]);
  const packed = zlibSync(new Uint8Array(cells.buffer));
  const data = decodeStreamPacket(
    JSON.stringify({
      kind: 'display',
      type: 'nav_msgs/msg/OccupancyGrid',
      message: {
        info: { width: 2, height: 2 },
        data_encoding: 'zlib-int8-base64',
        data: btoa(String.fromCharCode(...packed)),
      },
    }),
  );
  expect(data.message.data).toBeInstanceOf(Int8Array);
  expect([...data.message.data]).toEqual([0, 100, -1, 50]);
});

it('rejects truncated and excessive map output instead of silently clipping decompression', () => {
  for (const outputCells of [3, 5, 4000000]) {
    const packed = zlibSync(new Uint8Array(outputCells).fill(7));
    const packet = JSON.stringify({
      kind: 'display',
      type: 'nav_msgs/msg/OccupancyGrid',
      message: {
        info: { width: 2, height: 2 },
        data_encoding: 'zlib-int8-base64',
        data: btoa(String.fromCharCode(...packed)),
      },
    });
    expect(() => decodeStreamPacket(packet)).toThrow('栅格数量不匹配');
  }
});

it('keeps a full 600m map within its declared typed-array allocation across input chunks', () => {
  const packed = zlibSync(new Uint8Array(36000000));
  const packet = JSON.stringify({
    kind: 'display',
    type: 'nav_msgs/msg/OccupancyGrid',
    message: {
      info: { width: 6000, height: 6000 },
      data_encoding: 'zlib-int8-base64',
      data: btoa(String.fromCharCode(...packed)),
    },
  });
  const result = decodeStreamPacket(packet);
  expect(result.message.data).toBeInstanceOf(Int8Array);
  expect(result.message.data.byteLength).toBe(36000000);
});

it('decodes binary metadata and the original point byte layout without copying the payload', () => {
  const metadata = {
    kind: 'display',
    type: 'sensor_msgs/msg/PointCloud2',
    message: {
      width: 1,
      height: 1,
      point_step: 12,
      row_step: 12,
      is_bigendian: false,
      fields: ['x', 'y', 'z'].map((name, i) => ({ name, offset: i * 4, datatype: 7, count: 1 })),
    },
  };
  const json = new TextEncoder().encode(JSON.stringify(metadata));
  const packet = new ArrayBuffer(8 + json.length + 12);
  const view = new DataView(packet);
  view.setUint32(0, 0x42505843, false);
  view.setUint32(4, json.length, true);
  new Uint8Array(packet, 8, json.length).set(json);
  [1, 2, 3].forEach((v, i) => view.setFloat32(8 + json.length + i * 4, v, true));
  const data = decodeStreamPacket(packet);
  expect(data.message.data.buffer).toBe(packet);
  expect([...decodeCloud(data.message)]).toEqual([1, 2, 3]);
  expect(() => decodeStreamPacket(packet.slice(0, 10))).toThrow('截断');
  expect(() => decodeStreamPacket(new ArrayBuffer(8))).toThrow('封装');
  expect(decodeStreamPacket('{"kind":"state"}').kind).toBe('state');
});

it('keeps all batch time slices, byte ranges and transforms and rejects truncated payloads', () => {
  const items = [1, 2, 3].map((i) => ({
    kind: 'display',
    type: 'sensor_msgs/msg/PointCloud2',
    source_sequence: i,
    received_at: i / 100,
    transform: { x: i },
    stream_sequence: 7,
    message: {
      width: 1,
      height: 1,
      point_step: 12,
      row_step: 12,
      is_bigendian: false,
      fields: ['x', 'y', 'z'].map((name, j) => ({ name, offset: j * 4, datatype: 7, count: 1 })),
    },
    data_offset: (i - 1) * 12,
    data_length: 12,
  }));
  const json = new TextEncoder().encode(JSON.stringify({ kind: 'display_batch', displays: items }));
  const packet = new ArrayBuffer(8 + json.length + 36);
  const view = new DataView(packet);
  view.setUint32(0, 0x42505842, false);
  view.setUint32(4, json.length, true);
  new Uint8Array(packet, 8, json.length).set(json);
  for (let i = 0; i < 9; i++) view.setFloat32(8 + json.length + i * 4, i, true);
  const result = decodeStreamPacket(packet);
  expect(result.displays.map((item: any) => item.source_sequence)).toEqual([1, 2, 3]);
  for (let i = 0; i < 3; i++) {
    expect(result.displays[i].message.data.buffer).toBe(packet);
    expect([...decodeCloud(result.displays[i].message)]).toEqual([i * 3, i * 3 + 1, i * 3 + 2]);
    expect(result.displays[i].transform.x).toBe(i + 1);
    expect(result.displays[i].received_at).toBe((i + 1) / 100);
  }
  expect(() => decodeStreamPacket(packet.slice(0, -1))).toThrow('字节范围');
});
