// 相机只按显示对象的真实世界范围适配，不改变 ROS 顶点或 TF。
import * as THREE from 'three';

type Camera = THREE.PerspectiveCamera | THREE.OrthographicCamera;
type Objects = Iterable<[string, THREE.Object3D]>;

// 使用有效顶点包围球检查视锥；接收点数大于零不等于点云位于当前视野内。
export function pointCloudInView(group: THREE.Group, camera: THREE.Camera) {
  camera.updateMatrixWorld();
  group.updateWorldMatrix(true, true);
  const frustum = new THREE.Frustum().setFromProjectionMatrix(
    new THREE.Matrix4().multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse),
  );
  return group.children.some((object) => {
    const cloud = object as THREE.Points | THREE.Mesh;
    const hasPoints =
      object instanceof THREE.Points
        ? object.geometry.drawRange.count > 0
        : object.userData.pointCloud === true && object.userData.pointCount > 0;
    if (!hasPoints) return false;
    const bounds = cloud.geometry.boundingSphere;
    return bounds && frustum.intersectsSphere(bounds.clone().applyMatrix4(object.matrixWorld));
  });
}

// 优先合并有效点云包围盒；空层不进入签名，首条有效帧仍可触发适配。
export function selectFitBounds(clouds: Objects, objects: Objects) {
  const collect = (entries: Objects, source: string) => {
    const bounds = new THREE.Box3();
    const ids: string[] = [];
    for (const [id, object] of entries) {
      const box = new THREE.Box3().setFromObject(object);
      if (box.isEmpty() || ![...box.min.toArray(), ...box.max.toArray()].every(Number.isFinite))
        continue;
      bounds.union(box);
      ids.push(id);
    }
    return ids.length ? { bounds, signature: source + ':' + ids.sort().join(',') } : undefined;
  };
  return collect(clouds, 'cloud') ?? collect(objects, 'objects');
}

// A navigation map may cover 100 m while the robot and route occupy a few
// metres. Start the 2D view at the odometry anchor, or at the map centre until
// odometry arrives. The user can still zoom and pan to inspect the full map.
export function selectNavigationFitBounds(objects: Objects, mapIds: ReadonlySet<string>) {
  let map: { id: string; center: THREE.Vector3 } | undefined;
  for (const [id, object] of objects) {
    const anchor = object.userData.anchor as THREE.Vector3 | undefined;
    if (anchor && [anchor.x, anchor.y, anchor.z].every(Number.isFinite)) {
      const center = anchor.clone();
      return {
        bounds: new THREE.Box3().setFromCenterAndSize(center, new THREE.Vector3(16, 16, 2)),
        radius: 8,
        signature: 'navigation:robot:' + id,
      };
    }
    if (mapIds.has(id)) {
      const box = new THREE.Box3().setFromObject(object);
      if (!box.isEmpty() && [...box.min.toArray(), ...box.max.toArray()].every(Number.isFinite))
        map = { id, center: box.getCenter(new THREE.Vector3()) };
    }
  }
  if (!map) return undefined;
  return {
    bounds: new THREE.Box3().setFromCenterAndSize(map.center, new THREE.Vector3(16, 16, 2)),
    radius: 8,
    signature: 'navigation:map:' + map.id,
  };
}

// 包围球覆盖 xyz 全部跨度，预留 15% 边缘并给单点保留可操作的观察距离。
export function fitRadius(bounds: THREE.Box3) {
  return Math.max(2, bounds.getSize(new THREE.Vector3()).length() * 0.5 * 1.15);
}

// 随缩放、平移和跟随更新深度范围，允许在大范围场景内继续使用 OrbitControls。
export function updateCameraClipping(camera: Camera, target: THREE.Vector3, radius: number) {
  const distance = camera.position.distanceTo(target);
  const near = Math.max(0.01, distance - radius * 2);
  const far = Math.max(100, distance + radius * 4);
  if (camera.near === near && camera.far === far) return;
  camera.near = near;
  camera.far = far;
  camera.updateProjectionMatrix();
}

// 透视按较窄视场角容纳包围球，正交按较短视口边容纳范围，目标保留完整 xyz。
export function placeCamera(camera: Camera, center: THREE.Vector3, radius: number) {
  if (camera instanceof THREE.PerspectiveCamera) {
    const vertical = THREE.MathUtils.degToRad(camera.getEffectiveFOV()) / 2;
    const horizontal = Math.atan(Math.tan(vertical) * camera.aspect);
    const distance = radius / Math.sin(Math.min(vertical, horizontal));
    const direction = new THREE.Vector3(0.5, -0.62, 0.6).normalize();
    camera.position.copy(center).addScaledVector(direction, distance);
  } else {
    camera.position.copy(center).add(new THREE.Vector3(0, 0, radius * 2 + 1));
    camera.zoom = Math.min(camera.right - camera.left, camera.top - camera.bottom) / (2 * radius);
    camera.updateProjectionMatrix();
  }
  camera.lookAt(center);
  updateCameraClipping(camera, center, radius);
  camera.updateMatrixWorld();
}
