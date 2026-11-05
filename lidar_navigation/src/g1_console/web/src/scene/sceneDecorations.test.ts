// 场景只显示 RViz 声明的辅助对象，动态 frame 不能被画到固定原点。
import * as THREE from 'three';
import { expect, it } from 'vitest';
import { sceneDecorations } from './sceneDecorations';
import type { SceneAppearance } from '../api/types';

const appearance: SceneAppearance = {
  background: '#303030',
  grid: { visible: true, color: '#a0a0a4', alpha: 0.5, cell_size_m: 1, cell_count: 10 },
  axes: [],
};

it('renders a single ten metre XY grid with the reference color and alpha', () => {
  const group = sceneDecorations(appearance);
  expect(group.children).toHaveLength(1);
  const grid = group.children[0] as THREE.GridHelper;
  group.updateMatrixWorld(true);
  const bounds = new THREE.Box3().setFromObject(grid);
  expect(bounds.min.x).toBe(-5);
  expect(bounds.max.y).toBeCloseTo(5);
  expect(bounds.max.z).toBeCloseTo(-0.04);
  expect(grid.material.opacity).toBe(0.5);
  expect(grid.geometry.getAttribute('color').getX(0)).toBeCloseTo(160 / 255);
});

it('does not add unconfigured grids or axes', () => {
  expect(sceneDecorations().children).toHaveLength(0);
  expect(
    sceneDecorations({ ...appearance, grid: { ...appearance.grid, visible: false } }).children,
  ).toHaveLength(0);
  expect(() =>
    sceneDecorations({ ...appearance, axes: [{ frame: 'base_link', length_m: 1, radius_m: 0.1 }] }),
  ).toThrow('TF');
});
