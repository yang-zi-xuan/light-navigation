// 消息解码回归：端序、行 padding、地图编码与地面目标拾取。

import { describe, expect, it } from 'vitest';
import { decodeCloud, goalFromDrag, mapPixels } from './decode';
describe('ROS display decoding', () => {
  // 样本两行各有 padding，第二点含 NaN；检查端序和行跨度读取正确且非法点被跳过。
  it('reads organized big endian cloud with row padding and skips NaN', () => {
    const bytes = new Uint8Array(32);
    const view = new DataView(bytes.buffer);
    [1, 2, 3].forEach((v, i) => view.setFloat32(i * 4, v, false));
    [NaN, 4, 5].forEach((v, i) => view.setFloat32(16 + i * 4, v, false));
    const cloud = {
      data: [...bytes],
      fields: ['x', 'y', 'z'].map((name, i) => ({ name, offset: i * 4, datatype: 7, count: 1 })),
      width: 1,
      height: 2,
      point_step: 12,
      row_step: 16,
      is_bigendian: true,
    };
    expect([...decodeCloud(cloud)]).toEqual([1, 2, 3]);
    expect(() => decodeCloud({ ...cloud, data: [1] })).toThrow('字节数不足');
  });
  // 相同 0/-1 输入在旧二值与标准编码中应有相反明暗关系，验证显示语义按编码区分。
  it('preserves map encoding semantics', () => {
    const legacy = mapPixels([0, -1], 'bpx_legacy_binary'),
      normal = mapPixels([0, -1]);
    expect(legacy[0]).toBeLessThan(legacy[4]);
    expect(normal[0]).toBeGreaterThan(normal[4]);
  });
  // 拖动由 (2,3) 指向 (2,4)，应保留起点且得到朝向正 y 的 π/2 弧度。
  it('picks in ROS xy coordinates and derives yaw only from a drag', () => {
    expect(goalFromDrag({ x: 2, y: 3, z: 0 }, { x: 2, y: 4, z: 0 }, 'map')).toEqual({
      x: 2,
      y: 3,
      z: 0,
      yaw: Math.PI / 2,
      yawConfirmed: true,
      frame: 'map',
    });
  });
});
