// 新增显示类型回归：点云通道与着色、扫描、图像解码、协方差椭圆、Marker 降级。

import { describe, expect, it } from 'vitest';
import { decodeCloudChannels, decodeScan } from './decode';
import { colorPoints } from './cloudObjects';
import { ramp, robustRange } from './colormap';
import { decodeRawImage } from './image';
import { makeDisplay, shouldUpdateOdometry, expireTfFrames, disposeObject } from './objects';
import { covarianceObjects } from './covarianceObjects';
import * as THREE from 'three';
import { makeMarkerSnapshot } from './markers';
import { resolveStyle } from './style';
import { groupOf } from './layerKinds';
import type { Display, Layer } from '../api/types';

// 构造 3 个点、每点 x y z intensity 加一个打包 rgb 的小端点云，用于通道读取检查。
function cloudWithChannels() {
  const step = 20;
  const bytes = new Uint8Array(step * 3);
  const view = new DataView(bytes.buffer);
  const colors = [0xff0000, 0x00ff00, 0x0000ff];
  colors.forEach((rgb, i) => {
    [i, i * 2, 1 + i].forEach((v, k) => view.setFloat32(i * step + k * 4, v, true));
    view.setFloat32(i * step + 12, 10 * (i + 1), true);
    view.setUint32(i * step + 16, rgb, true);
  });
  return {
    data: [...bytes],
    fields: [
      { name: 'x', offset: 0, datatype: 7, count: 1 },
      { name: 'y', offset: 4, datatype: 7, count: 1 },
      { name: 'z', offset: 8, datatype: 7, count: 1 },
      { name: 'intensity', offset: 12, datatype: 7, count: 1 },
      { name: 'rgb', offset: 16, datatype: 6, count: 1 },
    ],
    width: 3,
    height: 1,
    point_step: step,
    row_step: step * 3,
    is_bigendian: false,
  };
}

describe('point cloud channels', () => {
  // intensity 与 rgb 与 xyz 共用同一组点索引，rgb 从 uint32 位模式拆成 0 到 1 的分量。
  it('reads intensity and packed rgb alongside xyz', () => {
    const { positions, intensity, rgb } = decodeCloudChannels(cloudWithChannels());
    expect([...positions]).toEqual([0, 0, 1, 1, 2, 2, 2, 4, 3]);
    expect([...intensity!]).toEqual([10, 20, 30]);
    expect([...rgb!]).toEqual([1, 0, 0, 0, 1, 0, 0, 0, 1]);
  });

  // 缺少可选字段时对应通道为 undefined，着色回退到高度并给出说明。
  it('falls back to height when the requested channel is missing', () => {
    const positions = new Float32Array([0, 0, 0, 0, 0, 1]);
    const style = resolveStyle('sensor_msgs/msg/PointCloud2', { colorBy: 'intensity' });
    const colored = colorPoints(positions, undefined, undefined, style);
    expect(colored.legend?.title).toBe('高度 z');
    expect(colored.warnings[0]).toContain('intensity');
  });

  // 自动模式优先 rgb，其次 intensity；单色模式不产生图例。
  it('chooses auto and flat modes', () => {
    const positions = new Float32Array([0, 0, 0, 1, 1, 1]);
    const rgb = new Float32Array([1, 0, 0, 0, 1, 0]);
    const auto = colorPoints(positions, new Float32Array([1, 2]), rgb, resolveStyle('PointCloud2'));
    expect([...auto.colors]).toEqual([1, 0, 0, 0, 1, 0]);
    expect(auto.legend).toBeUndefined();
    const flat = colorPoints(
      positions,
      undefined,
      undefined,
      resolveStyle('PointCloud2', { colorBy: 'flat', color: '#00ff00' }),
    );
    expect([...flat.colors.slice(0, 3)]).toEqual([0, 1, 0]);
  });

  // 色带两端亮度单调递增，稳健范围忽略离群点。
  it('uses a monotonic ramp and robust ranges', () => {
    const luminance = (c: number[]) => 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2];
    const samples = Array.from({ length: 11 }, (_, i) => luminance(ramp(i / 10)));
    expect(samples.every((v, i) => i === 0 || v > samples[i - 1])).toBe(true);
    const values = [...Array.from({ length: 98 }, (_, i) => i / 97), 500, -500];
    const [lo, hi] = robustRange(values);
    expect(lo).toBeGreaterThanOrEqual(0);
    expect(hi).toBeLessThanOrEqual(1);
  });
});

describe('laser scan', () => {
  // 极坐标按角度展开，null、范围外和 inf 射线被跳过。
  it('expands valid rays only', () => {
    const { positions } = decodeScan({
      angle_min: 0,
      angle_increment: Math.PI / 2,
      range_min: 0.1,
      range_max: 5,
      ranges: [1, null, 9, 2],
    });
    expect(positions.length).toBe(6);
    expect(positions[0]).toBeCloseTo(1);
    expect(positions[1]).toBeCloseTo(0);
    expect(positions[3]).toBeCloseTo(0);
    expect(positions[4]).toBeCloseTo(-2);
  });
});

describe('image decoding', () => {
  const bytes = (values: number[]) => values;
  // rgb8 与 bgr8 的通道顺序不同，step 大于一行像素时跳过行尾 padding。
  it('decodes rgb8 and bgr8 with row padding', () => {
    const data = bytes([10, 20, 30, 40, 50, 60, 99, 99, 70, 80, 90, 100, 110, 120, 99, 99]);
    const rgb = decodeRawImage({ width: 2, height: 2, encoding: 'rgb8', step: 8, data });
    expect([...rgb.rgba.slice(0, 4)]).toEqual([10, 20, 30, 255]);
    expect([...rgb.rgba.slice(8, 12)]).toEqual([70, 80, 90, 255]);
    const bgr = decodeRawImage({ width: 2, height: 2, encoding: 'bgr8', step: 8, data });
    expect([...bgr.rgba.slice(0, 4)]).toEqual([30, 20, 10, 255]);
  });

  // 16 位深度图按有效值范围拉伸，0 显示为黑色；不支持的编码和字节不足给出明确错误。
  it('stretches 16-bit depth and rejects bad input', () => {
    const view = new DataView(new ArrayBuffer(8));
    [0, 1000, 2000, 3000].forEach((v, i) => view.setUint16(i * 2, v, true));
    const depth = decodeRawImage({
      width: 2,
      height: 2,
      encoding: '16UC1',
      step: 4,
      data: [...new Uint8Array(view.buffer)],
    });
    expect([...depth.rgba.slice(0, 3)]).toEqual([0, 0, 0]);
    expect(depth.rgba[4]).toBe(40);
    expect(depth.rgba[12]).toBe(255);
    expect(() =>
      decodeRawImage({ width: 1, height: 1, encoding: 'bayer_rggb8', step: 1, data: [1] }),
    ).toThrow('编码');
    expect(() =>
      decodeRawImage({ width: 2, height: 2, encoding: 'mono8', step: 2, data: [1, 2] }),
    ).toThrow('不足');
  });
});

describe('3D objects', () => {
  const layer = (type: string): Layer => ({ id: 'x', topic: '/x', type, label: 'x' });
  const identity = { translation: { x: 1, y: 2, z: 0 }, rotation: { x: 0, y: 0, z: 0, w: 1 } };
  const display = (type: string, message: Record<string, any>): Display => ({
    kind: 'display',
    topic: '/x',
    type,
    frame: 'map',
    received_at: 0,
    message,
    transform: identity,
  });

  // RViz 位置形状是1σ：方差4/1/9对应直径4/2/6，姿态与位置独立解释。
  it('renders a full position covariance ellipsoid and rejects invalid covariance', () => {
    const covariance = Array(36).fill(0);
    covariance[0] = 4;
    covariance[7] = 1;
    covariance[14] = 9;
    const pose = { position: { x: 1, y: 2, z: 3 }, orientation: { x: 0, y: 0, z: 0, w: 1 } };
    const style = resolveStyle('Odometry');
    const result = covarianceObjects(pose, covariance, style);
    const ellipsoid = result.object.getObjectByName('position-covariance') as THREE.Mesh;
    expect(ellipsoid.scale.toArray()).toEqual([4, 2, 6]);
    expect(result.object.position.toArray()).toEqual([1, 2, 3]);
    expect((ellipsoid.material as THREE.MeshBasicMaterial).opacity).toBe(0.3);
    expect(covarianceObjects(pose, Array(36).fill(null), style).warnings).toHaveLength(1);
    expect(covarianceObjects(pose, undefined, style).object.children).toHaveLength(0);
    disposeObject(result.object);
  });

  // 零协方差无面积；有姿态方差时保留三轴投影盘和局部姿态。
  it('keeps zero covariance invisible and renders angular covariance projections', () => {
    const pose = {
      position: { x: 0, y: 0, z: 0 },
      orientation: { x: 0, y: 0, z: Math.SQRT1_2, w: Math.SQRT1_2 },
    };
    const style = resolveStyle('Odometry');
    const zero = covarianceObjects(pose, Array(36).fill(0), style);
    let meshes = 0;
    zero.object.traverse((child) => {
      if ((child as THREE.Mesh).isMesh) meshes++;
    });
    expect(meshes).toBe(0);
    const covariance = Array(36).fill(0);
    covariance[21] = 0.01;
    covariance[28] = 0.04;
    covariance[35] = 0.09;
    const result = covarianceObjects(pose, covariance, style);
    const roll = result.object.getObjectByName('roll-covariance')!;
    expect(roll.scale.x).toBeCloseTo(2 * Math.tan(0.2));
    expect(roll.scale.z).toBeCloseTo(2 * Math.tan(0.3));
    expect(result.object.getObjectByName('pitch-covariance')).toBeDefined();
    expect(result.object.getObjectByName('yaw-covariance')).toBeDefined();
    disposeObject(zero.object);
    disposeObject(result.object);
  });

  // 相关项决定椭球方向，不能仅根据三个对角项画固定XYZ椭球。
  it('orients correlated position uncertainty in the header frame', () => {
    const covariance = Array(36).fill(0);
    covariance[0] = covariance[7] = 2.5;
    covariance[1] = covariance[6] = 1.5;
    covariance[14] = 1;
    const pose = { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 1, w: 0 } };
    const result = covarianceObjects(pose, covariance, resolveStyle('Odometry'));
    const ellipsoid = result.object.getObjectByName('position-covariance')!;
    expect(ellipsoid.scale.x).toBeCloseTo(2);
    expect(ellipsoid.scale.y).toBeCloseTo(4);
    const major = new THREE.Vector3(0, 1, 0).applyQuaternion(ellipsoid.quaternion);
    expect(major.x).toBeCloseTo(Math.SQRT1_2);
    expect(major.y).toBeCloseTo(Math.SQRT1_2);
    // 位置误差相对header，pose的180°转向只用于姿态误差图形。
    expect(result.object.quaternion.toArray()).toEqual([0, 0, 0, 1]);
    disposeObject(result.object);
  });

  it('applies RViz odometry position and angle tolerances jointly', () => {
    const previous = { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } };
    const style = resolveStyle('Odometry', { position_tolerance: 0.1, angle_tolerance: 0.1 });
    expect(shouldUpdateOdometry(undefined, previous, style)).toBe(true);
    expect(
      shouldUpdateOdometry(previous, { ...previous, position: { x: 0.05, y: 0, z: 0 } }, style),
    ).toBe(false);
    expect(
      shouldUpdateOdometry(previous, { ...previous, position: { x: 0.1, y: 0, z: 0 } }, style),
    ).toBe(true);
    expect(
      shouldUpdateOdometry(
        previous,
        { ...previous, orientation: { x: 0, y: 0, z: Math.sin(0.1), w: Math.cos(0.1) } },
        style,
      ),
    ).toBe(true);
  });

  it('uses only configured TF frames and preserves the child to parent arrow', () => {
    const original = {
      header: { frame_id: 'base' },
      child_frame_id: 'sensor',
      transform: { translation: { x: 1, y: 0, z: 0 }, rotation: { x: 0, y: 0, z: 0, w: 1 } },
    };
    const message = display('tf2_msgs/msg/TFMessage', { transforms: [original] });
    message.localTime = performance.now();
    message.frame_transforms = [
      {
        ...original,
        header: { frame_id: 'map' },
        age_seconds: 0,
        transform: { translation: { x: 4, y: 0, z: 0 }, rotation: { x: 0, y: 0, z: 0, w: 1 } },
      },
    ];
    const rendered = makeDisplay(
      message,
      layer('TFMessage'),
      resolveStyle('TFMessage', { tf_frames: ['sensor'], tf_arrows: true, labels: false }),
    );
    const frame = rendered.object.children[0];
    const arrow = frame.children[1];
    expect(arrow.position.toArray()).toEqual([4, 0, 0]);
    const direction = new THREE.Vector3(1, 0, 0).applyQuaternion(arrow.quaternion);
    expect(direction.x).toBeCloseTo(-1);
    expect(expireTfFrames(rendered.object, message.localTime + 16000)).toBe(1);
    expect(rendered.object.children).toHaveLength(0);
    const hidden = makeDisplay(
      message,
      layer('TFMessage'),
      resolveStyle('TFMessage', { tf_frames: ['other'], labels: false }),
    );
    expect(hidden.count).toBe(0);
    disposeObject(rendered.object);
    disposeObject(hidden.object);
  });

  // 独立 Axes 没有 TF Display 的年龄淡出、名称、父子箭头和 Marker Scale。
  it('keeps independent axes at their configured size and color for an old valid transform', () => {
    const message = display('tf2_msgs/msg/TFMessage', { transforms: [] });
    message.localTime = performance.now();
    message.frame_transforms = [
      {
        header: { frame_id: 'map' },
        child_frame_id: 'base_link',
        age_seconds: 20,
        transform: { translation: { x: 4, y: 0, z: 0 }, rotation: { x: 0, y: 0, z: 0, w: 1 } },
      },
    ];
    const rendered = makeDisplay(
      message,
      layer('TFMessage'),
      resolveStyle('TFMessage', {
        tf_display_mode: 'axes',
        tf_frames: ['base_link'],
        tf_axes: false,
        tf_arrows: true,
        labels: true,
        tf_marker_scale: 9,
        axes_length: 1,
        axes_radius: 0.1,
      }),
    );
    expect(rendered.count).toBe(1);
    expect(rendered.warnings).toEqual([]);
    const frame = rendered.object.children[0];
    expect(frame.children).toHaveLength(1);
    const axes = frame.children[0];
    expect(axes.position.toArray()).toEqual([4, 0, 0]);
    expect(axes.children).toHaveLength(3);
    const xAxis = axes.children[0] as THREE.Mesh<THREE.CylinderGeometry, THREE.MeshBasicMaterial>;
    expect(xAxis.geometry.parameters.height).toBe(1);
    expect(xAxis.geometry.parameters.radiusTop).toBe(0.05);
    expect(expireTfFrames(rendered.object, message.localTime + 60000)).toBe(0);
    expect(rendered.object.children).toHaveLength(1);
    expect(xAxis.material.color.toArray()).toEqual([1, 0, 0]);
    expect(xAxis.material.opacity).toBe(1);
    disposeObject(rendered.object);
  });

  // 查询失败返回空帧集，即使原 TFMessage 仍带旧变换，也不能重新绘制该帧。
  it('hides independent axes and reports the missing transform from the resolved frame set', () => {
    const message = display('tf2_msgs/msg/TFMessage', {
      transforms: [
        {
          header: { frame_id: 'map' },
          child_frame_id: 'base_link',
          transform: identity,
        },
      ],
    });
    message.frame_transforms = [];
    message.warnings = ['base_link: missing transform from map'];
    const rendered = makeDisplay(
      message,
      layer('TFMessage'),
      resolveStyle('TFMessage', { tf_display_mode: 'axes', tf_frames: ['base_link'] }),
    );
    expect(rendered.object.children).toHaveLength(0);
    expect(rendered.count).toBe(0);
    expect(rendered.warnings).toEqual(message.warnings);
    disposeObject(rendered.object);
  });

  // Odometry 给出跟随锚点，坐标等于图层平移叠加位姿位置；目标位姿不提供锚点。
  it('anchors odometry in the fixed frame only', () => {
    const pose = { position: { x: 3, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } };
    const style = resolveStyle('Odometry');
    const odom = makeDisplay(
      display('nav_msgs/msg/Odometry', { pose: { pose, covariance: Array(36).fill(0) } }),
      layer('nav_msgs/msg/Odometry'),
      style,
    );
    expect(odom.object.userData.anchor.toArray()).toEqual([4, 2, 0]);
    const goal = makeDisplay(
      display('geometry_msgs/msg/PoseStamped', { pose }),
      layer('geometry_msgs/msg/PoseStamped'),
      resolveStyle('PoseStamped'),
    );
    expect(goal.object.userData.anchor).toBeUndefined();
    disposeObject(odom.object);
    disposeObject(goal.object);
  });

  it('renders SE2 yaw samples and clears an invalidated route', () => {
    const pose = { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } };
    for (const valid of [true, false]) {
      const route = makeDisplay(
        display('plan_interfaces/msg/Se2Path', {
          valid,
          plan_id: '3',
          poses: [pose, { ...pose, position: { x: 1, y: 0, z: 0 } }],
        }),
        layer('Se2Path'),
        resolveStyle('Se2Path'),
      );
      expect(route.count).toBe(valid ? 2 : 0);
      expect(route.object.children.length).toBe(valid ? 3 : 0);
      disposeObject(route.object);
    }
    const status = makeDisplay(
      { ...display('std_msgs/msg/String', { data: 'tracking' }), frame: '', transform: undefined },
      layer('String'),
      resolveStyle('String'),
    );
    expect(status.count).toBe(0);
    expect(status.warnings).toEqual([]);
    expect(status.object.position.toArray()).toEqual([0, 0, 0]);
    disposeObject(status.object);
    expect(() =>
      makeDisplay(
        { ...display('nav_msgs/msg/Path', { poses: [] }), transform: undefined },
        layer('Path'),
        resolveStyle('Path'),
      ),
    ).toThrow('缺少到固定坐标系的 TF');
  });

  it('keeps the occupancy raster below paths and draws compact moving discs', () => {
    const grid = makeDisplay(
      display('nav_msgs/msg/OccupancyGrid', {
        info: {
          width: 2,
          height: 2,
          resolution: 0.5,
          origin: { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
        },
        data: [0, 100, -1, 0],
      }),
      layer('OccupancyGrid'),
      resolveStyle('OccupancyGrid'),
    );
    const raster = grid.object.children[0].children[0] as THREE.Mesh;
    expect(raster.position.z).toBe(-0.08);
    const discs = makeDisplay(
      display('plan_interfaces/msg/DynamicObstacleArray', {
        valid: true,
        obstacles: [
          {
            center: { x: 2, y: 3 },
            velocity: { x: 0.05, y: 0 },
            radius: 0.3,
            uncertainty_radius: 12,
            velocity_uncertainty: 4,
          },
          {
            center: { x: 4, y: 5 },
            velocity: { x: 1, y: 0 },
            radius: 0.4,
            uncertainty_radius: 12,
            velocity_uncertainty: 4,
          },
        ],
      }),
      layer('DynamicObstacleArray'),
      resolveStyle('DynamicObstacleArray'),
    );
    expect(discs.count).toBe(2);
    expect(discs.object.children).toHaveLength(3);
    const firstRing = discs.object.children[0] as THREE.Mesh<THREE.RingGeometry>;
    expect(firstRing.geometry.parameters.outerRadius).toBe(0.3);
    expect(firstRing.position.toArray()).toEqual([2, 3, 0.06]);
    const arrow = discs.object.children[2] as THREE.ArrowHelper;
    expect(arrow.position.toArray()).toEqual([4, 5, 0.07]);
    expect(arrow.line.scale.y).toBeCloseTo(0.38);
    disposeObject(grid.object);
    disposeObject(discs.object);
  });

  // PoseArray、Polygon 和 LaserScan 生成对应数量的元素。
  it('builds pose arrays, polygons and scans', () => {
    const pose = { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } };
    const poses = makeDisplay(
      display('geometry_msgs/msg/PoseArray', { poses: [pose, pose, pose] }),
      layer('PoseArray'),
      resolveStyle('PoseArray'),
    );
    expect(poses.count).toBe(3);
    expect(poses.object.children).toHaveLength(3);
    const polygon = makeDisplay(
      display('geometry_msgs/msg/PolygonStamped', {
        polygon: {
          points: [
            { x: 0, y: 0, z: 0 },
            { x: 1, y: 0, z: 0 },
            { x: 1, y: 1, z: 0 },
          ],
        },
      }),
      layer('PolygonStamped'),
      resolveStyle('PolygonStamped'),
    );
    expect(polygon.count).toBe(3);
    const scan = makeDisplay(
      display('sensor_msgs/msg/LaserScan', {
        angle_min: 0,
        angle_increment: 0.1,
        range_min: 0.1,
        range_max: 5,
        ranges: [1, 2, null],
        intensities: [],
      }),
      layer('LaserScan'),
      resolveStyle('LaserScan'),
    );
    expect(scan.count).toBe(2);
    expect(() =>
      makeDisplay({ ...display('x/msg/Unknown', {}) }, layer('x/msg/Unknown'), resolveStyle('x')),
    ).toThrow('待扩展');
  });

  // 网格模型等未支持的 Marker 只跳过对应对象并给出计数，其余对象照常显示。
  it('skips unsupported markers instead of failing the layer', () => {
    const pose = { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } };
    const sphere = {
      type: 2,
      pose,
      scale: { x: 1, y: 1, z: 1 },
      color: { r: 1, g: 0, b: 0, a: 1 },
    };
    const mesh = { type: 10, pose, scale: { x: 1, y: 1, z: 1 } };
    const snapshot = makeMarkerSnapshot({
      ...display('visualization_msgs/msg/MarkerArray', { markers: [sphere, mesh, mesh] }),
      transforms: [identity, identity, identity],
    });
    expect(snapshot.children).toHaveLength(1);
    expect(snapshot.userData.warnings).toEqual(['2 个网格模型标记暂未支持']);
    disposeObject(snapshot);
  });

  // 三角面与逐点着色折线按点数生成对象；顶点数不足三的倍数时多余点被忽略。
  it('builds triangle lists and vertex-colored lines', () => {
    const pose = { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } };
    const points = [0, 1, 2, 3].map((x) => ({ x, y: 0, z: 0 }));
    const colors = points.map(() => ({ r: 1, g: 0, b: 0, a: 1 }));
    const triangles = {
      type: 11,
      pose,
      points,
      colors,
      scale: { x: 1, y: 1, z: 1 },
      color: { r: 1, g: 1, b: 1, a: 1 },
    };
    const strip = {
      type: 4,
      pose,
      points,
      colors,
      scale: { x: 0.1, y: 0, z: 0 },
      color: { r: 1, g: 1, b: 1, a: 1 },
    };
    const snapshot = makeMarkerSnapshot({
      ...display('visualization_msgs/msg/MarkerArray', { markers: [triangles, strip] }),
      transforms: [identity, identity],
    });
    expect(snapshot.children).toHaveLength(2);
    expect(snapshot.userData.warnings).toEqual([]);
    disposeObject(snapshot);
  });
});

describe('layer kinds and style', () => {
  // 图层按消息类型归组，样式数值被限制在可渲染范围内。
  it('groups layers and clamps style values', () => {
    expect(groupOf('sensor_msgs/msg/LaserScan')).toBe('cloud');
    expect(groupOf('sdf_interfaces/msg/SdfMap')).toBe('map');
    expect(groupOf('sensor_msgs/msg/CompressedImage')).toBe('image');
    expect(groupOf('visualization_msgs/msg/Marker')).toBe('marker');
    const style = resolveStyle('PointCloud2', { size: 5, alpha: -1, trail: 99999 });
    expect(style.size).toBe(0.3);
    expect(style.alpha).toBe(0);
    expect(resolveStyle('PointCloud2', { alpha: 0 }).alpha).toBe(0);
    expect(resolveStyle('PointCloud2', { alpha: 7 }).alpha).toBe(1);
    expect(style.trail).toBe(2000);
    expect(resolveStyle('Odometry').trail).toBe(0);
  });
});
