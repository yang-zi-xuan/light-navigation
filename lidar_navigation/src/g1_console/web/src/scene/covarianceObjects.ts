// 按 RViz CovarianceVisual 的位置椭球和姿态投影解释 ROS 6×6 位姿协方差。
// 数学规则来源与版本见 DESIGN.md。

import * as THREE from 'three';
import type { Pose } from '../api/types';
import type { LayerStyle } from './style';
import { rosColor } from './threeUtils';
import { shapeMaterial } from './shapeMaterial';

type EigenSystem = { values: number[]; vectors: number[][] };

// 对称 2×2/3×3 矩阵用有界 Jacobi 旋转对角化，返回按列排列的单位特征向量。
function diagonalize(matrix: number[][]): EigenSystem | undefined {
  const n = matrix.length;
  const a = matrix.map((row) => [...row]);
  const vectors = Array.from({ length: n }, (_, i) =>
    Array.from({ length: n }, (_, j) => Number(i === j)),
  );
  const tolerance = Math.max(1, ...a.flat().map(Math.abs)) * 1e-12;
  for (let iteration = 0; iteration < 32; iteration++) {
    let p = 0,
      q = 1;
    for (let i = 0; i < n; i++)
      for (let j = i + 1; j < n; j++) {
        if (Math.abs(a[i][j]) > Math.abs(a[p][q])) [p, q] = [i, j];
      }
    if (Math.abs(a[p][q]) <= tolerance) break;
    const angle = 0.5 * Math.atan2(2 * a[p][q], a[q][q] - a[p][p]);
    const c = Math.cos(angle),
      s = Math.sin(angle);
    const app = a[p][p],
      aqq = a[q][q],
      apq = a[p][q];
    for (let k = 0; k < n; k++) {
      if (k !== p && k !== q) {
        const akp = a[k][p],
          akq = a[k][q];
        a[k][p] = a[p][k] = c * akp - s * akq;
        a[k][q] = a[q][k] = s * akp + c * akq;
      }
      const vkp = vectors[k][p],
        vkq = vectors[k][q];
      vectors[k][p] = c * vkp - s * vkq;
      vectors[k][q] = s * vkp + c * vkq;
    }
    a[p][p] = c * c * app - 2 * s * c * apq + s * s * aqq;
    a[q][q] = s * s * app + 2 * s * c * apq + c * c * aqq;
    a[p][q] = a[q][p] = 0;
  }
  const values = a.map((row, i) => row[i]);
  if (values.some((value) => value < -tolerance)) return undefined;
  return { values: values.map((value) => Math.max(0, value)), vectors };
}

// ROS 数组按行存储；RViz 的列主序 Eigen 映射再读下三角等效于读取原数组上三角。
function submatrix(covariance: number[], indices: number[]) {
  return indices.map((i) => indices.map((j) => covariance[Math.min(i, j) * 6 + Math.max(i, j)]));
}

// 将协方差特征向量嵌入位置椭球或姿态投影平面，保持原坐标轴方向。
function rotation(eigen: EigenSystem, plane: 'xy' | 'xz' | 'xyz') {
  const v = eigen.vectors;
  const matrix =
    plane === 'xyz'
      ? new THREE.Matrix4().set(
          v[0][0],
          v[0][1],
          v[0][2],
          0,
          v[1][0],
          v[1][1],
          v[1][2],
          0,
          v[2][0],
          v[2][1],
          v[2][2],
          0,
          0,
          0,
          0,
          1,
        )
      : plane === 'xy'
        ? new THREE.Matrix4().set(
            v[0][0],
            v[0][1],
            0,
            0,
            v[1][0],
            v[1][1],
            0,
            0,
            0,
            0,
            1,
            0,
            0,
            0,
            0,
            1,
          )
        : new THREE.Matrix4().set(
            v[0][0],
            0,
            v[0][1],
            0,
            0,
            1,
            0,
            0,
            v[1][0],
            0,
            v[1][1],
            0,
            0,
            0,
            0,
            1,
          );
  return new THREE.Quaternion().setFromRotationMatrix(matrix);
}

// 透明协方差曲面沿用 RViz 颜色值，透明时关闭深度写入以显示重叠误差形状。
function surface(color: string, opacity: number) {
  return shapeMaterial(rosColor(color), opacity);
}

// RViz 将标准差角转换为偏移平面上的线性半径，89° 上限避免 tan 在90°发散。
function angularDiameter(variance: number, scale: number) {
  return 2 * Math.tan(Math.min(Math.sqrt(variance) * scale, (89 * Math.PI) / 180));
}

// 位置协方差相对 header frame；姿态协方差按配置选择 pose 局部方向或 header 固定方向。
export function covarianceObjects(
  pose: Pose,
  values: (number | null)[] | undefined,
  style: LayerStyle,
) {
  const object = new THREE.Group();
  const warnings: string[] = [];
  object.position.set(pose.position.x, pose.position.y, pose.position.z);
  if (!style.covariance_visible || !values) return { object, warnings };
  if (values.length !== 36 || values.some((value) => value === null || !Number.isFinite(value))) {
    warnings.push('位姿协方差包含缺失或非有限数值');
    return { object, warnings };
  }
  const covariance = values as number[];
  const pose2d = covariance[14] <= 0 && covariance[21] <= 0 && covariance[28] <= 0;
  const position = diagonalize(submatrix(covariance, pose2d ? [0, 1] : [0, 1, 2]));
  if (!position) warnings.push('位置协方差存在负特征值');
  else if (position.values.some((value) => value > 0)) {
    const mesh = new THREE.Mesh(
      new THREE.SphereGeometry(0.5, 24, 16),
      surface(style.covariance_position_color, style.covariance_position_alpha),
    );
    mesh.name = 'position-covariance';
    mesh.quaternion.copy(rotation(position, pose2d ? 'xy' : 'xyz'));
    const diameters = position.values.map(
      (value) => 2 * Math.sqrt(value) * style.covariance_position_scale,
    );
    mesh.scale.set(diameters[0], diameters[1], pose2d ? 0.001 : diameters[2]);
    object.add(mesh);
  }

  const orientation = new THREE.Group();
  if (style.covariance_orientation_frame === 'local') orientation.quaternion.copy(pose.orientation);
  const offset = style.covariance_orientation_offset;
  const material = () =>
    surface(style.covariance_orientation_color, style.covariance_orientation_alpha);
  if (pose2d) {
    if (covariance[35] < 0) warnings.push('yaw 协方差为负值');
    else if (covariance[35] > 0) {
      const cone = new THREE.Mesh(new THREE.ConeGeometry(0.5, 1, 24), material());
      cone.name = 'yaw-covariance';
      cone.scale.set(
        angularDiameter(covariance[35], style.covariance_orientation_scale) * offset,
        offset,
        0.001,
      );
      const coneFrame = new THREE.Group();
      coneFrame.rotation.z = Math.PI / 2;
      coneFrame.position.x = 0.49115 * offset;
      coneFrame.add(cone);
      orientation.add(coneFrame);
    }
  } else {
    const axes = [
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(0, 1, 0),
      new THREE.Vector3(0, 0, 1),
    ];
    for (const [index, indices] of [
      [4, 5],
      [3, 5],
      [3, 4],
    ].entries()) {
      const eigen = diagonalize(submatrix(covariance, indices));
      if (!eigen) {
        warnings.push('姿态协方差存在负特征值');
        continue;
      }
      if (eigen.values.every((value) => value === 0)) continue;
      const frame = new THREE.Group();
      frame.position.copy(axes[index]).multiplyScalar(offset);
      if (index === 0)
        frame.quaternion
          .setFromAxisAngle(axes[0], Math.PI / 2)
          .multiply(new THREE.Quaternion().setFromAxisAngle(axes[2], Math.PI / 2));
      if (index === 1) frame.quaternion.setFromAxisAngle(axes[1], Math.PI / 2);
      if (index === 2) frame.quaternion.setFromAxisAngle(axes[0], Math.PI / 2);
      const disk = new THREE.Mesh(new THREE.CylinderGeometry(0.5, 0.5, 1, 32), material());
      disk.name = ['roll-covariance', 'pitch-covariance', 'yaw-covariance'][index];
      disk.quaternion.copy(rotation(eigen, 'xz'));
      disk.scale.set(
        angularDiameter(eigen.values[0], style.covariance_orientation_scale) * offset,
        0.001,
        angularDiameter(eigen.values[1], style.covariance_orientation_scale) * offset,
      );
      frame.add(disk);
      orientation.add(frame);
    }
  }
  object.add(orientation);
  return { object, warnings };
}
