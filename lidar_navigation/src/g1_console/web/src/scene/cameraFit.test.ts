// 相机数学验收：世界坐标范围必须落在视锥内，点坐标和图层变换保持原值。
import { describe, expect, it } from 'vitest';
import * as THREE from 'three';
import {
  fitRadius,
  placeCamera,
  pointCloudInView,
  selectFitBounds,
  selectNavigationFitBounds,
  updateCameraClipping,
} from './cameraFit';

// 检查八个包围盒角点的投影，覆盖横纵范围、深度裁剪和相机方向。
function expectVisible(bounds: THREE.Box3, camera: THREE.Camera) {
  camera.updateMatrixWorld();
  for (const x of [bounds.min.x, bounds.max.x])
    for (const y of [bounds.min.y, bounds.max.y])
      for (const z of [bounds.min.z, bounds.max.z]) {
        const projected = new THREE.Vector3(x, y, z).project(camera);
        expect(Math.abs(projected.x)).toBeLessThanOrEqual(1);
        expect(Math.abs(projected.y)).toBeLessThanOrEqual(1);
        expect(Math.abs(projected.z)).toBeLessThanOrEqual(1);
      }
}

describe('camera fit', () => {
  it('distinguishes a received cloud outside the camera from a visible transformed cloud', () => {
    const geometry = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-1, -1, 0),
      new THREE.Vector3(1, 1, 0),
    ]);
    geometry.computeBoundingSphere();
    geometry.setDrawRange(0, 2);
    const points = new THREE.Points(geometry);
    const group = new THREE.Group();
    group.add(points);
    const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 100);
    camera.position.set(0, 0, 10);
    camera.lookAt(0, 0, 0);
    expect(pointCloudInView(group, camera)).toBe(true);
    points.position.set(0, 0, -1000);
    expect(pointCloudInView(group, camera)).toBe(false);
    camera.position.z = -990;
    camera.lookAt(0, 0, -1000);
    expect(pointCloudInView(group, camera)).toBe(true);
    geometry.setDrawRange(0, 0);
    expect(pointCloudInView(group, camera)).toBe(false);
    geometry.dispose();
  });
  it.each([0.35, 1, 2.4])('fits a tall distant cloud at aspect %s', (aspect) => {
    const bounds = new THREE.Box3(
      new THREE.Vector3(-6337161, 5434585, -28667414),
      new THREE.Vector3(-6337089.5, 5434623.5, -28667122),
    );
    const camera = new THREE.PerspectiveCamera(45, aspect, 0.05, 400);
    camera.up.set(0, 0, 1);
    const center = bounds.getCenter(new THREE.Vector3());
    placeCamera(camera, center, fitRadius(bounds));
    expectVisible(bounds, camera);
    expect(camera.position.z).toBeLessThan(-28000000);
  });

  it('fits a large vertical scene and expands clipping after zooming out', () => {
    const bounds = new THREE.Box3(
      new THREE.Vector3(-20, -30, 1000),
      new THREE.Vector3(20, 30, 9000),
    );
    const camera = new THREE.PerspectiveCamera(45, 1.4, 0.05, 400);
    camera.up.set(0, 0, 1);
    const center = bounds.getCenter(new THREE.Vector3());
    const radius = fitRadius(bounds);
    placeCamera(camera, center, radius);
    expectVisible(bounds, camera);
    camera.position.sub(center).multiplyScalar(8).add(center);
    camera.lookAt(center);
    updateCameraClipping(camera, center, radius);
    expectVisible(bounds, camera);
    expect(camera.far).toBeGreaterThan(400);
  });

  it.each([0.3, 2])('fits orthographic bounds at aspect %s', (aspect) => {
    const bounds = new THREE.Box3(
      new THREE.Vector3(2000, -4000, 500),
      new THREE.Vector3(2800, -3900, 700),
    );
    const camera = new THREE.OrthographicCamera(-10 * aspect, 10 * aspect, 10, -10, 0.1, 400);
    camera.up.set(0, 1, 0);
    placeCamera(camera, bounds.getCenter(new THREE.Vector3()), fitRadius(bounds));
    expectVisible(bounds, camera);
    expect(camera.position.z).toBeGreaterThan(bounds.max.z);
  });

  it('prioritizes a transformed cloud over a distant auxiliary object', () => {
    const geometry = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-1, -2, 3),
      new THREE.Vector3(4, 5, 6),
    ]);
    const cloud = new THREE.Points(geometry);
    cloud.position.set(100, 200, 300);
    const auxiliary = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1));
    auxiliary.position.set(-100000, 0, 0);
    const selection = selectFitBounds([['cloud', cloud]], [['auxiliary', auxiliary]])!;
    expect(selection.bounds.min.toArray()).toEqual([99, 198, 303]);
    expect(selection.bounds.max.toArray()).toEqual([104, 205, 306]);
    expect(selection.signature).toBe('cloud:cloud');
    expect(cloud.position.toArray()).toEqual([100, 200, 300]);
    expect([...geometry.getAttribute('position').array]).toEqual([-1, -2, 3, 4, 5, 6]);
  });

  it('waits for nonempty data and falls back only to finite auxiliary bounds', () => {
    const empty = new THREE.Group();
    expect(selectFitBounds([['cloud', empty]], [['cloud', empty]])).toBeUndefined();
    const auxiliary = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1));
    expect(selectFitBounds([['cloud', empty]], [['aux', auxiliary]])?.signature).toBe(
      'objects:aux',
    );
    empty.add(
      new THREE.Points(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(1, 2, 3)])),
    );
    expect(selectFitBounds([['cloud', empty]], [['aux', auxiliary]])?.signature).toBe(
      'cloud:cloud',
    );
    auxiliary.position.z = Infinity;
    expect(selectFitBounds([], [['aux', auxiliary]])).toBeUndefined();
  });

  it('uses a local metre-scale 2D window instead of fitting the full map', () => {
    const map = new THREE.Group();
    const raster = new THREE.Mesh(new THREE.PlaneGeometry(100, 100));
    map.add(raster);
    const ids = new Set(['esdf']);
    const mapOnly = selectNavigationFitBounds([['esdf', map]], ids)!;
    expect(mapOnly.radius).toBe(8);
    expect(mapOnly.signature).toBe('navigation:map:esdf');
    expect(mapOnly.bounds.getSize(new THREE.Vector3()).x).toBe(16);
    const robot = new THREE.Group();
    robot.userData.anchor = new THREE.Vector3(23, -7, 0);
    const focused = selectNavigationFitBounds(
      [
        ['esdf', map],
        ['navigation_body', robot],
      ],
      ids,
    )!;
    expect(focused.signature).toBe('navigation:robot:navigation_body');
    expect(focused.bounds.getCenter(new THREE.Vector3()).toArray()).toEqual([23, -7, 0]);
    expect(selectNavigationFitBounds([['route', new THREE.Group()]], ids)).toBeUndefined();
  });
});
