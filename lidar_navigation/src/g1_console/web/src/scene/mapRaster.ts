import * as THREE from 'three';
import { mapPixels } from './decode';

// 单通道保存原栅格，palette 在 GPU 中着色。2048 分块支持较小纹理上限的设备，
// 6000x6000 地图纹理数据为 36 MB，避免每次生成 144 MB 的 RGBA 临时数组。
export function mapRaster(
  data: ArrayLike<number>,
  width: number,
  height: number,
  resolution: number,
  encoding: string | undefined,
  alpha: number,
) {
  const group = new THREE.Group();
  const palette = new THREE.DataTexture(
    mapPixels(
      Array.from({ length: 256 }, (_, i) => i),
      encoding,
    ),
    256,
    1,
    THREE.RGBAFormat,
  );
  palette.magFilter = palette.minFilter = THREE.NearestFilter;
  palette.needsUpdate = true;
  for (let y = 0; y < height; y += 2048) {
    for (let x = 0; x < width; x += 2048) {
      const w = Math.min(2048, width - x),
        h = Math.min(2048, height - y);
      const cells = new Uint8Array(w * h);
      for (let row = 0; row < h; row++)
        for (let col = 0; col < w; col++) cells[row * w + col] = data[(y + row) * width + x + col];
      const texture = new THREE.DataTexture(cells, w, h, THREE.RedFormat);
      texture.magFilter = texture.minFilter = THREE.NearestFilter;
      texture.unpackAlignment = 1;
      texture.needsUpdate = true;
      const material = new THREE.MeshBasicMaterial({
        map: texture,
        transparent: true,
        opacity: alpha,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      material.onBeforeCompile = (shader) => {
        shader.uniforms.mapPalette = { value: palette };
        shader.fragmentShader =
          'uniform sampler2D mapPalette;\n' +
          shader.fragmentShader.replace(
            '#include <map_fragment>',
            `float cell = floor(texture2D(map, vMapUv).r * 255.0 + 0.5);
           diffuseColor *= texture2D(mapPalette, vec2((cell + 0.5) / 256.0, 0.5));`,
          );
      };
      material.customProgramCacheKey = () => 'occupancy-palette-v1';
      // disposeObject 已释放各 tile 的 map；共享 palette 可重复 dispose，Three 会清理一次。
      material.addEventListener('dispose', () => palette.dispose());
      const plane = new THREE.Mesh(
        new THREE.PlaneGeometry(w * resolution, h * resolution),
        material,
      );
      plane.position.set((x + w / 2) * resolution, (y + h / 2) * resolution, -0.08);
      group.add(plane);
    }
  }
  return group;
}
