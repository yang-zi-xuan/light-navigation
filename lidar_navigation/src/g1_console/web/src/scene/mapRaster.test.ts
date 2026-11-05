import { expect, it } from 'vitest';
import * as THREE from 'three';
import { mapRaster } from './mapRaster';
import { disposeObject } from './threeUtils';

it('tiles full-resolution large maps into bounded single-channel textures', () => {
  const cells = new Int8Array(6000 * 6000);
  cells[5999] = -1;
  const group = mapRaster(cells, 6000, 6000, 0.1, 'map', 0.8);
  expect(group.children).toHaveLength(9);
  let bytes = 0;
  for (const child of group.children) {
    const mesh = child as THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>;
    const texture = mesh.material.map! as THREE.DataTexture;
    expect(texture.format).toBe(THREE.RedFormat);
    expect(texture.image.width).toBeLessThanOrEqual(2048);
    expect(texture.image.height).toBeLessThanOrEqual(2048);
    bytes += texture.image.data!.byteLength;
    expect(mesh.position.z).toBe(-0.08);
  }
  expect(bytes).toBe(36000000);
  const tile = group.children[2] as THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>;
  expect((tile.material.map! as THREE.DataTexture).image.data![1903]).toBe(255);
  disposeObject(group);
});
