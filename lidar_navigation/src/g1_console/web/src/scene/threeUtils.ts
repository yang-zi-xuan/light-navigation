// Three 对象的通用工具：资源释放、ROS 位姿写入和折线生成。

import * as THREE from 'three';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import type { Pose } from '../api/types';
import { shapeMaterial } from './shapeMaterial';

// RViz 颜色数值直接送入显示缓冲；配置颜色不经过 Three 默认的 sRGB 输入解码。
export function rosColor(value: THREE.ColorRepresentation) {
  if (value instanceof THREE.Color) return value.clone();
  return typeof value === 'number'
    ? new THREE.Color().setHex(value, THREE.LinearSRGBColorSpace)
    : new THREE.Color().setStyle(value, THREE.LinearSRGBColorSpace);
}

// 遍历整棵显示对象树，释放每个几何体、材质及材质贴图，供图层替换或场景卸载使用。
export function disposeObject(object: THREE.Object3D) {
  // 几何体、材质和贴图分别释放，移出场景本身不会回收 GPU 资源。
  object.traverse((child) => {
    const mesh = child as THREE.Mesh;
    mesh.geometry?.dispose();
    const materials = mesh.material
      ? Array.isArray(mesh.material)
        ? mesh.material
        : [mesh.material]
      : [];
    materials.forEach((material) => {
      (material as THREE.MeshBasicMaterial).map?.dispose();
      material.dispose();
    });
  });
}

// 把 ROS position 和四元数写入 Three 对象的局部位姿，父组负责源 frame 到 fixed frame 的变换。
export function applyPose(object: THREE.Object3D, pose?: Pose) {
  if (!pose) return;
  object.position.set(pose.position.x, pose.position.y, pose.position.z);
  object.quaternion.set(
    pose.orientation.x,
    pose.orientation.y,
    pose.orientation.z,
    pose.orientation.w,
  );
}

type Point = { x: number; y: number; z: number };

// 将 ROS 点数组转为折线；segments 为真时每两个点构成独立线段，colors 与点等长时启用逐点颜色。
export function line(
  points: Point[],
  color: THREE.ColorRepresentation,
  segments = false,
  colors?: { r: number; g: number; b: number }[],
  opacity = 1,
) {
  const geometry = new THREE.BufferGeometry().setFromPoints(
    points.map((p) => new THREE.Vector3(p.x, p.y, p.z)),
  );
  const perVertex = !!colors && colors.length >= points.length && points.length > 0;
  if (perVertex)
    geometry.setAttribute(
      'color',
      new THREE.Float32BufferAttribute(
        colors!.slice(0, points.length).flatMap((c) => [c.r, c.g, c.b]),
        3,
      ),
    );
  const material = new THREE.LineBasicMaterial({
    color: perVertex ? 0xffffff : rosColor(color),
    vertexColors: perVertex,
    transparent: opacity < 1,
    opacity,
  });
  return segments ? new THREE.LineSegments(geometry, material) : new THREE.Line(geometry, material);
}

type MarkerColor = { r: number; g: number; b: number; a?: number };

// RViz LINE_LIST/LINE_STRIP 的 scale.x 是米制宽度，逐点 RGBA 完整替代统一颜色。
export function metricLine(
  points: Point[],
  color: THREE.ColorRepresentation,
  width: number,
  segments = false,
  colors?: MarkerColor[],
  opacity = 1,
) {
  const positions: number[] = [],
    rgb: number[] = [],
    alpha: number[] = [];
  const perVertex = colors?.length === points.length && points.length > 0;
  const step = segments ? 2 : 1;
  for (let i = 0; i + 1 < points.length; i += step) {
    for (const index of [i, i + 1]) {
      const p = points[index];
      positions.push(p.x, p.y, p.z);
      if (perVertex) {
        const c = colors![index];
        rgb.push(c.r, c.g, c.b);
        alpha.push(c.a ?? 1);
      }
    }
  }
  const geometry = new LineSegmentsGeometry().setPositions(positions);
  if (perVertex) geometry.setColors(rgb);
  const transparent = perVertex ? alpha.some((a) => a < 1) : opacity < 1;
  const material = new LineMaterial({
    color: perVertex ? new THREE.Color(1, 1, 1) : rosColor(color),
    linewidth: width,
    worldUnits: true,
    vertexColors: perVertex,
    opacity: perVertex ? 1 : opacity,
    transparent,
    depthWrite: !transparent,
  });
  if (perVertex) {
    // LineMaterial 原生只有 RGB；两个端点 alpha 随同一线段插值，保持 Marker 的 RGBA。
    const buffer = new THREE.InstancedInterleavedBuffer(new Float32Array(alpha), 2, 1);
    geometry.setAttribute('instanceAlphaStart', new THREE.InterleavedBufferAttribute(buffer, 1, 0));
    geometry.setAttribute('instanceAlphaEnd', new THREE.InterleavedBufferAttribute(buffer, 1, 1));
    material.vertexShader =
      'attribute float instanceAlphaStart;\nattribute float instanceAlphaEnd;\nvarying float lineAlpha;\n' +
      material.vertexShader.replace(
        'void main() {',
        'void main() {\nlineAlpha = position.y < 0.5 ? instanceAlphaStart : instanceAlphaEnd;',
      );
    material.fragmentShader =
      'varying float lineAlpha;\n' +
      material.fragmentShader.replace('float alpha = opacity;', 'float alpha = lineAlpha;');
  }
  const result = new LineSegments2(geometry, material);
  result.visible = positions.length > 0 && width > 0;
  return result;
}

// 绘制沿局部 x 轴的实心箭头；两段直径直接对应 RViz Arrow::set 的输入。
export function metricArrow(
  shaftLength: number,
  shaftDiameter: number,
  headLength: number,
  headDiameter: number,
  color: THREE.ColorRepresentation,
  opacity = 1,
  headColor: THREE.ColorRepresentation = color,
) {
  const group = new THREE.Group();
  const material = (value: THREE.ColorRepresentation) => shapeMaterial(rosColor(value), opacity);
  if (shaftLength > 0 && shaftDiameter > 0) {
    const shaft = new THREE.Mesh(
      new THREE.CylinderGeometry(shaftDiameter / 2, shaftDiameter / 2, shaftLength, 12),
      material(color),
    );
    shaft.rotation.z = -Math.PI / 2;
    shaft.position.x = shaftLength / 2;
    group.add(shaft);
  }
  if (headLength > 0 && headDiameter > 0) {
    const head = new THREE.Mesh(
      new THREE.ConeGeometry(headDiameter / 2, headLength, 12),
      material(headColor),
    );
    head.rotation.z = -Math.PI / 2;
    head.position.x = shaftLength + headLength / 2;
    group.add(head);
  }
  return group;
}

// RViz Axes::set 把名为 radius 的属性直接作为单位圆柱直径缩放，轴色固定为 RGB。
export function makeAxes(length: number, radius: number) {
  const group = new THREE.Group();
  for (const [index, color] of [0xff0000, 0x00ff00, 0x0000ff].entries()) {
    const axis = new THREE.Mesh(
      new THREE.CylinderGeometry(radius / 2, radius / 2, length, 12),
      shapeMaterial(rosColor(color)),
    );
    if (index === 0) axis.rotation.z = -Math.PI / 2;
    if (index === 2) axis.rotation.x = Math.PI / 2;
    axis.position.setComponent(index, length / 2);
    group.add(axis);
  }
  return group;
}
