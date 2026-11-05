// 只生成对应 RViz 启用的固定网格与坐标轴，动态坐标轴由 TF 图层提供。
import * as THREE from 'three';
import type { SceneAppearance } from '../api/types';
import { makeAxes } from './threeUtils';

export function sceneDecorations(appearance?: SceneAppearance, frame = 'map') {
  const group = new THREE.Group();
  if (!appearance) return group;
  const spec = appearance.grid;
  if (spec.visible) {
    const color = new THREE.Color().setStyle(spec.color, THREE.LinearSRGBColorSpace);
    const grid = new THREE.GridHelper(
      spec.cell_size_m * spec.cell_count,
      spec.cell_count,
      color,
      color,
    );
    grid.rotation.x = Math.PI / 2;
    // The map raster sits below this grid; navigation lines remain above both.
    grid.position.z = -0.04;
    grid.material.transparent = spec.alpha < 1;
    grid.material.opacity = spec.alpha;
    group.add(grid);
  }
  for (const axes of appearance.axes) {
    if (axes.frame !== frame && axes.frame !== '<Fixed Frame>')
      throw new Error('固定坐标轴缺少到 ' + axes.frame + ' 的 TF 图层');
    group.add(makeAxes(axes.length_m, axes.radius_m));
  }
  return group;
}
