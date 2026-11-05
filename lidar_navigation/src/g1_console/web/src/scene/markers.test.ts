// Marker 显示回归：逐对象变换、独立寿命与空快照。

import { expect, it } from 'vitest';
import { makeMarkerSnapshot, expireMarkers } from './markers';
import { disposeObject } from './objects';
import type { Display } from '../api/types';
import { markerObject } from './markerObjects';
import * as THREE from 'three';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import type { ShapeMaterial } from './shapeMaterial';
// 用独立 TF 与 1 s 剩余寿命构造一个球体，检查其 frame 平移并在无新消息时按期删除。
it('expires markers independently of new messages and respects each frame', () => {
  const time = performance.now();
  const display: Display = {
    kind: 'display',
    topic: '/markers',
    type: 'visualization_msgs/msg/MarkerArray',
    frame: 'map',
    received_at: 0,
    localTime: time,
    transforms: [{ translation: { x: 2, y: 3, z: 0 }, rotation: { x: 0, y: 0, z: 0, w: 1 } }],
    marker_lifetime_remaining_seconds: [1],
    message: {
      markers: [
        {
          type: 2,
          pose: { position: { x: 0, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
          scale: { x: 0.2, y: 0.2, z: 0.2 },
          color: { r: 1, g: 0, b: 0, a: 1 },
        },
      ],
    },
  };
  const object = makeMarkerSnapshot(display);
  expect(object.children[0].position.toArray()).toEqual([2, 3, 0]);
  expireMarkers(object, time + 1001);
  expect(object.children.length).toBe(0);
  disposeObject(object);
});
// 空全量快照应生成无子对象的图层，避免已删除的 Marker 继续显示。
it('an empty snapshot clears the display', () => {
  const object = makeMarkerSnapshot({ message: { markers: [] } } as unknown as Display);
  expect(object.children.length).toBe(0);
});

// 路径宽度来自米制 scale.x，LINE_LIST 每对点成段，RGBA逐点颜色替代全局色。
it('preserves metric marker line width, segment pairing and vertex alpha', () => {
  const points = [0, 1, 4, 5].map((x) => ({ x, y: 0, z: 0.3 }));
  const colors = points.map((_, i) => ({ r: i / 3, g: 0.5, b: 1, a: i / 3 }));
  const result = markerObject({
    type: 5,
    points,
    colors,
    scale: { x: 0.3, y: 0, z: 0 },
    color: { r: 0, g: 0, b: 0, a: 0 },
  });
  const line = result.object.children[0] as LineSegments2;
  expect(line.material.worldUnits).toBe(true);
  expect(line.material.linewidth).toBe(0.3);
  expect(line.geometry.getAttribute('instanceStart').count).toBe(2);
  expect(line.geometry.getAttribute('instanceStart').getX(1)).toBe(4);
  expect(line.geometry.getAttribute('instanceEnd').getX(1)).toBe(5);
  expect(line.geometry.getAttribute('instanceAlphaStart').getX(0)).toBe(0);
  expect(line.geometry.getAttribute('instanceAlphaEnd').getX(1)).toBe(1);
  expect(line.material.opacity).toBe(1);
  expect(line.material.transparent).toBe(true);
  disposeObject(result.object);
});

it('uses point colors without multiplying the global sphere-list color', () => {
  const result = markerObject({
    type: 7,
    points: [{ x: 1, y: 2, z: 3 }],
    colors: [{ r: 0.7, g: 0, b: 0.7, a: 0.25 }],
    scale: { x: 0.35, y: 0.35, z: 0.1 },
    color: { r: 0, g: 1, b: 0, a: 0.1 },
  });
  const mesh = result.object.children[0] as THREE.Mesh<
    THREE.InstancedBufferGeometry,
    THREE.ShaderMaterial
  >;
  const rgba = mesh.geometry.getAttribute('markerColor');
  expect(rgba.getX(0)).toBeCloseTo(0.7);
  expect(rgba.getY(0)).toBe(0);
  expect(rgba.getZ(0)).toBeCloseTo(0.7);
  expect(rgba.getW(0)).toBe(0.25);
  expect(mesh.material.transparent).toBe(true);
  expect(mesh.material.uniforms.sphereSize.value.toArray()).toEqual([0.35, 0.35]);
  expect(mesh.geometry.instanceCount).toBe(1);
  disposeObject(result.object);
});

// SPHERE_LIST的深度尺寸不改变RViz圆片，单个SPHERE仍由三维球体表示。
it('renders sphere lists as camera-facing xy discs independently of scale z', () => {
  const marker = {
    type: 7,
    points: [{ x: 1, y: 2, z: 3 }],
    color: { r: 1, g: 0.5, b: 0, a: 1 },
    scale: { x: 0.35, y: 0.2, z: 0.01 },
  };
  const first = markerObject(marker).object;
  const second = markerObject({ ...marker, scale: { ...marker.scale, z: 10 } }).object;
  const a = first.children[0] as THREE.Mesh<THREE.InstancedBufferGeometry, THREE.ShaderMaterial>;
  const b = second.children[0] as THREE.Mesh<THREE.InstancedBufferGeometry, THREE.ShaderMaterial>;
  expect(a.material.uniforms.sphereSize.value.toArray()).toEqual([0.35, 0.2]);
  expect(a.material.uniforms.sphereSize.value.equals(b.material.uniforms.sphereSize.value)).toBe(
    true,
  );
  expect(a.geometry.boundingSphere!.radius).toBeCloseTo(b.geometry.boundingSphere!.radius);
  expect(a.geometry.getAttribute('position').array).toEqual(new Float32Array([1, 2, 3]));
  const sphere = markerObject({ ...marker, type: 2 }).object;
  expect((sphere.children[0] as THREE.Mesh).geometry.type).toBe('SphereGeometry');
  for (const object of [first, second, sphere]) disposeObject(object);
});

it('uses point-arrow scale as shaft diameter, head diameter and head length', () => {
  const result = markerObject({
    type: 0,
    points: [
      { x: 0, y: 0, z: 0 },
      { x: 2, y: 0, z: 0 },
    ],
    scale: { x: 0.1, y: 0.4, z: 0.5 },
    color: { r: 1, g: 0.55, b: 0, a: 0.4 },
  });
  const arrow = result.object.children[0];
  const shaft = arrow.children[0] as THREE.Mesh<THREE.CylinderGeometry, THREE.MeshBasicMaterial>;
  const head = arrow.children[1] as THREE.Mesh<THREE.ConeGeometry, THREE.MeshBasicMaterial>;
  expect(shaft.geometry.parameters.height).toBe(1.5);
  expect(shaft.geometry.parameters.radiusTop).toBe(0.05);
  expect(head.geometry.parameters.height).toBe(0.5);
  expect(head.geometry.parameters.radius).toBe(0.2);
  expect(shaft.material.color.g).toBe(0.55);
  expect(head.material.opacity).toBe(0.4);
  disposeObject(result.object);
});

// TF渐隐仍通过公共color/opacity接口修改Shape材质，shader使用同一颜色对象和当前alpha。
it('retains color and alpha updates in RViz-lit solid shapes', () => {
  const result = markerObject({
    type: 2,
    scale: { x: 1, y: 2, z: 3 },
    color: { r: 0.7, g: 0.5, b: 0.2, a: 1 },
  });
  const mesh = result.object.children[0] as THREE.Mesh<THREE.SphereGeometry, ShapeMaterial>;
  const material = mesh.material;
  expect(material.uniforms.surfaceColor.value).toBe(material.color);
  material.color.setRGB(0.7, 0.7, 0.7);
  material.opacity = 0.4;
  material.onBeforeRender(null!, null!, null!, null!, null!, null!);
  expect(material.uniforms.surfaceColor.value.toArray()).toEqual([0.7, 0.7, 0.7]);
  expect(material.uniforms.surfaceAlpha.value).toBe(0.4);
  expect(material.toneMapped).toBe(false);
  disposeObject(result.object);
});
