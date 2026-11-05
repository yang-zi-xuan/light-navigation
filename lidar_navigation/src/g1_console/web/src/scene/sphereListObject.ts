// RViz RM_SPHERES 使用朝相机圆片，xy 是米制宽高，z 不参与绘图。
// billboard.vert 和 shaded_circle.frag 的已核验版本见 DESIGN.md。

import * as THREE from 'three';

type Point = { x: number; y: number; z: number };
type Rgba = { r: number; g: number; b: number; a: number };

const sphereVertex = `
  attribute vec2 corner;
  attribute vec4 markerColor;
  uniform vec3 localCameraPosition;
  uniform vec2 sphereSize;
  varying vec2 circlePosition;
  varying vec4 pointColor;
  void main() {
    vec3 delta = localCameraPosition - position;
    vec3 at = length(delta) > 0.0 ? normalize(delta) : vec3(0.0, 0.0, 1.0);
    vec3 right = cross(vec3(0.0, 1.0, 0.0), at);
    if (length(right) < 0.000001) right = cross(vec3(1.0, 0.0, 0.0), at);
    right = normalize(right);
    vec3 up = normalize(cross(at, right));
    vec3 vertex = position + corner.x * sphereSize.x * right + corner.y * sphereSize.y * up;
    gl_Position = projectionMatrix * modelViewMatrix * vec4(vertex, 1.0);
    circlePosition = corner;
    pointColor = markerColor;
  }
`;

const sphereFragment = `
  varying vec2 circlePosition;
  varying vec4 pointColor;
  void main() {
    float centerWeight = (0.25 - dot(circlePosition, circlePosition)) * 4.0;
    if (centerWeight <= 0.0 || pointColor.a < 1.0 / 255.0) discard;
    vec3 shaded = mix(0.8 * pointColor.rgb, pointColor.rgb, centerWeight);
    gl_FragColor = vec4(shaded, pointColor.a);
  }
`;

// 每个Marker点保存一份位置和RGBA，四角与索引共用，显示预算与其他Marker列表相同。
export function sphereListObject(
  points: Point[],
  colors: Rgba[] | undefined,
  color: Rgba,
  scale: Point,
) {
  const count = Math.min(points.length, 20000);
  const perPoint = colors?.length === points.length;
  const positions = new Float32Array(count * 3);
  const rgba = new Float32Array(count * 4);
  let transparent = false;
  for (let i = 0; i < count; i++) {
    const point = points[i];
    const value = perPoint ? colors![i] : color;
    positions.set([point.x, point.y, point.z], i * 3);
    rgba.set([value.r, value.g, value.b, value.a], i * 4);
    transparent ||= value.a < 1;
  }
  const geometry = new THREE.InstancedBufferGeometry();
  geometry.setAttribute('position', new THREE.InstancedBufferAttribute(positions, 3));
  geometry.setAttribute('markerColor', new THREE.InstancedBufferAttribute(rgba, 4));
  geometry.setAttribute(
    'corner',
    new THREE.Float32BufferAttribute([-0.5, -0.5, 0.5, -0.5, 0.5, 0.5, -0.5, 0.5], 2),
  );
  geometry.setIndex([0, 1, 2, 0, 2, 3]);
  geometry.instanceCount = count;
  if (count > 0) {
    geometry.computeBoundingSphere();
    geometry.computeBoundingBox();
    const halfDiagonal = Math.hypot(scale.x, scale.y) / 2;
    geometry.boundingSphere!.radius += halfDiagonal;
    geometry.boundingBox!.expandByScalar(halfDiagonal);
  }
  const material = new THREE.ShaderMaterial({
    uniforms: {
      localCameraPosition: { value: new THREE.Vector3() },
      sphereSize: { value: new THREE.Vector2(scale.x, scale.y) },
    },
    vertexShader: sphereVertex,
    fragmentShader: sphereFragment,
    side: THREE.DoubleSide,
    transparent,
    depthWrite: !transparent,
    toneMapped: false,
  });
  const object = new THREE.Mesh(geometry, material);
  object.visible = count > 0 && scale.x > 0 && scale.y > 0;
  const localCamera = new THREE.Vector3();
  object.onBeforeRender = (_renderer, _scene, camera) => {
    camera.getWorldPosition(localCamera);
    object.worldToLocal(localCamera);
    material.uniforms.localCameraPosition.value.copy(localCamera);
    material.uniformsNeedUpdate = true;
  };
  return object;
}
