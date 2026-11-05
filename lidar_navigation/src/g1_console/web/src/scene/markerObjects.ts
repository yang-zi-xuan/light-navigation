// 单个 visualization_msgs/Marker 到 Three 对象的转换，坐标与 Marker 消息一致。

import * as THREE from 'three';
import { applyPose, metricLine, metricArrow } from './threeUtils';
import { makeLabel } from './labels';
import { sphereListObject } from './sphereListObject';
import { shapeMaterial } from './shapeMaterial';

type Rgb = { r: number; g: number; b: number };

// 返回给定 Marker 类型的显示名称，供未支持类型的警告使用。
const TYPE_NAMES: Record<number, string> = { 9: '文字', 10: '网格模型', 11: '三角面' };

// 把 Marker 点数组转为 BufferGeometry；colors 与点等长时附带逐点颜色属性。
function trianglesGeometry(points: any[], colors?: Rgb[]) {
  const usable = points.length - (points.length % 3);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute(
    'position',
    new THREE.Float32BufferAttribute(
      points.slice(0, usable).flatMap((p) => [p.x, p.y, p.z]),
      3,
    ),
  );
  const perVertex = !!colors && colors.length >= usable && usable > 0;
  if (perVertex)
    geometry.setAttribute(
      'color',
      new THREE.Float32BufferAttribute(
        colors!.slice(0, usable).flatMap((c) => [c.r, c.g, c.b]),
        3,
      ),
    );
  return { geometry, perVertex };
}

// 按 Marker.type 创建局部几何并应用 Marker.pose，颜色和尺寸取消息中的 color/scale。
// 遇到当前没有渲染通路的类型时返回 unsupported 说明，由调用方计入警告而不是让整层失败。
export function markerObject(m: any): { object: THREE.Group; unsupported?: string } {
  const group = new THREE.Group();
  applyPose(group, m.pose);
  const color = new THREE.Color(m.color?.r ?? 0.2, m.color?.g ?? 0.7, m.color?.b ?? 0.8);
  const alpha = m.color?.a ?? 1;
  const scale = m.scale ?? { x: 0.1, y: 0.1, z: 0.1 };
  const points = m.points ?? [];
  const material = () =>
    new THREE.MeshBasicMaterial({ color, transparent: alpha < 1, opacity: alpha });
  switch (m.type) {
    case 4:
    case 5:
      group.add(metricLine(points, color, scale.x, m.type === 5, m.colors, alpha));
      break;
    case 8:
      group.add(
        new THREE.Points(
          new THREE.BufferGeometry().setFromPoints(
            points.map((p: any) => new THREE.Vector3(p.x, p.y, p.z)),
          ),
          new THREE.PointsMaterial({
            color,
            size: Math.max(0.02, scale.x),
            transparent: alpha < 1,
            opacity: alpha,
          }),
        ),
      );
      break;
    case 7:
      group.add(
        sphereListObject(points, m.colors, { r: color.r, g: color.g, b: color.b, a: alpha }, scale),
      );
      break;
    case 6: {
      const geometry = new THREE.BoxGeometry(1, 1, 1);
      // 立方体列表共用一份几何与材质，最多绘制 20000 个实例。
      const count = Math.min(points.length, 20000);
      const perPoint = m.colors?.length === points.length;
      const instanceMaterial = material();
      if (perPoint) instanceMaterial.color.setRGB(1, 1, 1);
      const mesh = new THREE.InstancedMesh(geometry, instanceMaterial, count);
      const matrix = new THREE.Matrix4(),
        q = new THREE.Quaternion(),
        s = new THREE.Vector3(scale.x, scale.y, scale.z);
      for (let i = 0; i < count; i++) {
        // 每个实例矩阵由该点位置、单位旋转及公共 scale 合成；存在逐点颜色时另写入实例颜色。
        matrix.compose(new THREE.Vector3(points[i].x, points[i].y, points[i].z), q, s);
        mesh.setMatrixAt(i, matrix);
        if (perPoint) {
          const c = m.colors[i];
          mesh.setColorAt(i, new THREE.Color(c.r, c.g, c.b));
        }
      }
      if (perPoint) {
        const alphas = Float32Array.from(m.colors.slice(0, count), (c: any) => c.a ?? 1);
        geometry.setAttribute('markerAlpha', new THREE.InstancedBufferAttribute(alphas, 1));
        instanceMaterial.opacity = 1;
        instanceMaterial.transparent = alphas.some((a) => a < 1);
        instanceMaterial.depthWrite = !instanceMaterial.transparent;
        instanceMaterial.onBeforeCompile = (shader) => {
          shader.vertexShader =
            'attribute float markerAlpha;\nvarying float markerPointAlpha;\n' +
            shader.vertexShader.replace(
              'void main() {',
              'void main() {\nmarkerPointAlpha = markerAlpha;',
            );
          shader.fragmentShader =
            'varying float markerPointAlpha;\n' +
            shader.fragmentShader.replace(
              '#include <color_fragment>',
              '#include <color_fragment>\ndiffuseColor.a = markerPointAlpha;',
            );
        };
        instanceMaterial.customProgramCacheKey = () => 'marker-instance-rgba';
      }
      group.add(mesh);
      break;
    }
    case 0: {
      if (points.length === 1) return { object: group, unsupported: 'ARROW 仅提供一个端点' };
      if (points.length === 2) {
        const start = new THREE.Vector3(points[0].x, points[0].y, points[0].z);
        const delta = new THREE.Vector3(points[1].x, points[1].y, points[1].z).sub(start);
        const length = delta.length();
        const head = scale.z === 0 ? length * 0.23 : Math.max(0, Math.min(scale.z, length));
        const arrow = metricArrow(length - head, scale.x, head, scale.y, color, alpha);
        arrow.position.copy(start);
        if (length > 0)
          arrow.quaternion.setFromUnitVectors(new THREE.Vector3(1, 0, 0), delta.normalize());
        group.add(arrow);
      } else {
        // RViz 无端点箭头的默认比例为 0.77/0.23，scale 是整体 xyz 缩放。
        const arrow = metricArrow(0.77, 1, 0.23, 2, color, alpha);
        arrow.scale.set(scale.x, scale.y, scale.z);
        group.add(arrow);
      }
      break;
    }
    case 1:
    case 2:
    case 3: {
      const geometry =
        m.type === 1
          ? new THREE.BoxGeometry(1, 1, 1)
          : m.type === 2
            ? new THREE.SphereGeometry(0.5, 16, 12)
            : new THREE.CylinderGeometry(0.5, 0.5, 1, 16);
      // Three 圆柱默认沿 y 轴，绕 x 轴旋转 90° 后与 ROS Marker 的 z 轴方向对应。
      if (m.type === 3) geometry.rotateX(Math.PI / 2);
      const mesh = new THREE.Mesh(geometry, shapeMaterial(color, alpha));
      mesh.scale.set(scale.x, scale.y, scale.z);
      group.add(mesh);
      break;
    }
    case 9:
      // TEXT_VIEW_FACING：scale.z 为字高，文字始终面向相机。
      if (m.text) {
        const label = makeLabel(
          m.text,
          '#' + color.getHexString(THREE.LinearSRGBColorSpace),
          scale.z,
          false,
        );
        label.material.opacity = alpha;
        group.add(label);
      }
      break;
    case 11: {
      const { geometry, perVertex } = trianglesGeometry(points, m.colors);
      group.add(
        new THREE.Mesh(
          geometry,
          new THREE.MeshBasicMaterial({
            color: perVertex ? 0xffffff : color,
            vertexColors: perVertex,
            side: THREE.DoubleSide,
            transparent: alpha < 1,
            opacity: alpha,
          }),
        ),
      );
      break;
    }
    default:
      return { object: group, unsupported: TYPE_NAMES[m.type] ?? '类型 ' + m.type };
  }
  return { object: group };
}
