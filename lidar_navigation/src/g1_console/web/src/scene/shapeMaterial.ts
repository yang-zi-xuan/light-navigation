// RViz Shape 使用白色相机方向光、黑色场景环境光和顶点Lambert插值。
// source: RViz Humble 4e2b27b7、Ogre v1.12.1，证据见 DESIGN.md。

import * as THREE from 'three';

export type ShapeMaterial = THREE.ShaderMaterial & { color: THREE.Color };

const shapeVertex = `
  uniform vec3 surfaceColor;
  varying vec3 litColor;
  void main() {
    vec3 viewNormal = normalize(normalMatrix * normal);
    litColor = surfaceColor * max(viewNormal.z, 0.0);
    gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  }
`;

const shapeFragment = `
  uniform float surfaceAlpha;
  varying vec3 litColor;
  void main() {
    gl_FragColor = vec4(litColor, surfaceAlpha);
  }
`;

// color和opacity沿用Three材质接口，TF渐隐更新同一颜色对象，每次绘图同步透明度。
export function shapeMaterial(value: THREE.Color, opacity = 1): ShapeMaterial {
  const color = value.clone();
  const material = Object.assign(
    new THREE.ShaderMaterial({
      uniforms: { surfaceColor: { value: color }, surfaceAlpha: { value: opacity } },
      vertexShader: shapeVertex,
      fragmentShader: shapeFragment,
      transparent: opacity < 1,
      depthWrite: opacity >= 1,
      toneMapped: false,
    }),
    { color },
  );
  material.opacity = opacity;
  material.onBeforeRender = () => {
    material.uniforms.surfaceAlpha.value = material.opacity;
    material.uniformsNeedUpdate = true;
  };
  return material;
}
