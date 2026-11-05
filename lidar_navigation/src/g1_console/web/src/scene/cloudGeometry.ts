// 点云几何与材质：Points 使用像素，Flat Squares 使用逐点朝向相机的米制四边形。
import * as THREE from 'three';
import type { LayerStyle } from './style';

export type CloudObject =
  | THREE.Points<THREE.BufferGeometry, THREE.PointsMaterial>
  | THREE.Mesh<THREE.InstancedBufferGeometry, THREE.ShaderMaterial>;
export type CloudMaterial = THREE.PointsMaterial | THREE.ShaderMaterial;

// RViz billboard.vert 在每个点的局部坐标系中计算相机方向，TF 由 modelViewMatrix 应用。
const billboardVertex = `
  attribute vec2 corner;
  attribute vec3 color;
  uniform vec3 localCameraPosition;
  uniform float pointSize;
  varying vec3 pointColor;
  void main() {
    vec3 delta = localCameraPosition - position;
    vec3 at = length(delta) > 0.0 ? normalize(delta) : vec3(0.0, 0.0, 1.0);
    vec3 right = cross(vec3(0.0, 1.0, 0.0), at);
    if (length(right) < 0.000001) right = cross(vec3(1.0, 0.0, 0.0), at);
    right = normalize(right);
    vec3 up = normalize(cross(at, right));
    vec3 vertex = position + pointSize * (corner.x * right + corner.y * up);
    gl_Position = projectionMatrix * modelViewMatrix * vec4(vertex, 1.0);
    pointColor = color;
  }
`;

const billboardFragment = `
  uniform float opacity;
  uniform bool legacyColor;
  varying vec3 pointColor;
  void main() {
    gl_FragColor = vec4(pointColor, opacity);
    if (legacyColor) {
      #include <colorspace_fragment>
    }
  }
`;

export function usesFlatSquares(style: LayerStyle) {
  return style.size_mode === 'meters';
}

// 单个历史图层共享同一材质，样式变化更新 uniform，不按输入帧编译 shader。
export function pointMaterial(style: LayerStyle): CloudMaterial {
  if (usesFlatSquares(style)) {
    return new THREE.ShaderMaterial({
      uniforms: {
        localCameraPosition: { value: new THREE.Vector3() },
        pointSize: { value: style.size },
        opacity: { value: style.alpha },
        legacyColor: { value: style.color_transformer !== 'rviz' },
      },
      vertexShader: billboardVertex,
      fragmentShader: billboardFragment,
      transparent: style.alpha < 1,
      depthWrite: style.color_transformer !== 'rviz' || style.alpha >= 1,
      side: THREE.DoubleSide,
      toneMapped: false,
    });
  }
  const material = new THREE.PointsMaterial({
    size: style.size_mode === 'pixels' ? style.size_pixels : style.size,
    vertexColors: true,
    sizeAttenuation: style.size_mode === 'meters',
    transparent: style.alpha < 1,
    depthWrite: style.color_transformer !== 'rviz' || style.alpha >= 1,
    opacity: style.alpha,
    toneMapped: false,
  });
  // RViz 图层保留原始 RGB；点云工作台的 sRGB 输出只作用于 legacy 图层。
  material.onBeforeCompile = (shader) => {
    if (material.userData.rvizColor)
      shader.fragmentShader = shader.fragmentShader.replace('#include <colorspace_fragment>', '');
  };
  material.customProgramCacheKey = () =>
    material.userData.rvizColor ? 'rviz-point-color' : 'legacy-point-color';
  updatePointMaterial(material, style);
  return material;
}

// 更新当前材质的尺寸和透明度；Points 与 Flat Squares 切换由历史层重建相应几何。
export function updatePointMaterial(material: CloudMaterial, style: LayerStyle) {
  if (material instanceof THREE.ShaderMaterial) {
    material.uniforms.pointSize.value = style.size;
    material.uniforms.opacity.value = style.alpha;
    material.uniforms.legacyColor.value = style.color_transformer !== 'rviz';
  } else {
    const rvizColor = style.color_transformer === 'rviz';
    if (material.userData.rvizColor !== rvizColor) {
      material.userData.rvizColor = rvizColor;
      material.needsUpdate = true;
    }
    material.userData.rvizPixels =
      style.color_transformer === 'rviz' && style.size_mode === 'pixels';
    material.userData.pointPixelSize = style.size_pixels;
    const pixelRatio = material.userData.rvizPixels ? (material.userData.pixelRatio ?? 1) : 1;
    material.size = style.size_mode === 'pixels' ? style.size_pixels / pixelRatio : style.size;
    const attenuation = style.size_mode === 'meters';
    if (material.sizeAttenuation !== attenuation) {
      material.sizeAttenuation = attenuation;
      material.needsUpdate = true;
    }
  }
  if (material.transparent !== style.alpha < 1) material.needsUpdate = true;
  material.transparent = style.alpha < 1;
  material.depthWrite = style.color_transformer !== 'rviz' || style.alpha >= 1;
  material.opacity = style.alpha;
}

// Three 会再次乘 renderer 像素比；抵消这一倍乘，使 RViz Size(Pixels) 保持实际像素数。
export function setPointPixelRatio(material: THREE.PointsMaterial, pixelRatio: number) {
  if (!material.userData.rvizPixels || material.userData.pixelRatio === pixelRatio) return;
  material.userData.pixelRatio = pixelRatio;
  material.size = material.userData.pointPixelSize / pixelRatio;
  material.needsUpdate = true;
}

// position 和 color 均为每个源点一条的缓冲，四边形只保留公共四顶点及六索引。
export function createCloudObject(count: number, material: CloudMaterial): CloudObject {
  const flat = material instanceof THREE.ShaderMaterial;
  const geometry = flat ? new THREE.InstancedBufferGeometry() : new THREE.BufferGeometry();
  for (const name of ['position', 'color']) {
    const data = new Float32Array(count * 3);
    const attribute = flat
      ? new THREE.InstancedBufferAttribute(data, 3)
      : new THREE.BufferAttribute(data, 3);
    geometry.setAttribute(name, attribute.setUsage(THREE.DynamicDrawUsage));
  }
  let object: CloudObject;
  if (flat) {
    geometry.setAttribute(
      'corner',
      new THREE.Float32BufferAttribute([-0.5, -0.5, 0.5, -0.5, 0.5, 0.5, -0.5, 0.5], 2),
    );
    geometry.setIndex([0, 1, 2, 0, 2, 3]);
    object = new THREE.Mesh(geometry as THREE.InstancedBufferGeometry, material);
    const localCamera = new THREE.Vector3();
    object.onBeforeRender = (_renderer, _scene, camera) => {
      camera.getWorldPosition(localCamera);
      object.worldToLocal(localCamera);
      material.uniforms.localCameraPosition.value.copy(localCamera);
      material.uniformsNeedUpdate = true;
    };
  } else {
    object = new THREE.Points(geometry, material);
    object.onBeforeRender = (renderer) => setPointPixelRatio(material, renderer.getPixelRatio());
  }
  object.userData.pointCloud = true;
  setCloudCount(object, count);
  return object;
}

// 渲染数量与有效点数分别保存，零点 Mesh 不提交任何实例。
export function setCloudCount(object: CloudObject, count: number) {
  object.userData.pointCount = count;
  if (object.geometry instanceof THREE.InstancedBufferGeometry) {
    object.geometry.instanceCount = count;
    object.geometry.setDrawRange(0, 6);
  } else {
    object.geometry.setDrawRange(0, count);
  }
}
