// 对照 RViz Humble 的颜色变换、map palette 和米制方格，避免恢复网页自定颜色。
import { describe, expect, it } from 'vitest';
import * as THREE from 'three';
import { colorPoints, makeCloud } from './cloudObjects';
import { CloudHistory } from './cloudHistory';
import { decodeCloudChannels, mapPixels, type Cloud } from './decode';
import { fullRange, rvizRainbow } from './colormap';
import { resolveStyle } from './style';
import {
  createCloudObject,
  pointMaterial,
  setPointPixelRatio,
  updatePointMaterial,
} from './cloudGeometry';
import type { Display } from '../api/types';

const style = () =>
  resolveStyle('PointCloud2', { color_transformer: 'rviz', colorBy: 'intensity' });
const positions = new Float32Array([0, 0, 0, 1, 2, 3, 2, 3, 4]);

describe('legacy point-cloud compatibility', () => {
  it('keeps three logical pixels, original flat color and height ramp', () => {
    const legacy = resolveStyle('PointCloud2', {
      color_transformer: 'legacy',
      colorBy: 'flat',
      color: '#24f5dc',
      size_pixels: 3,
      alpha: 0.5,
    });
    const material = pointMaterial(legacy) as THREE.PointsMaterial;
    setPointPixelRatio(material, 2);
    expect(material.size).toBe(3);
    expect(material.sizeAttenuation).toBe(false);
    expect(material.depthWrite).toBe(true);
    const colored = colorPoints(positions, undefined, undefined, legacy);
    [36 / 255, 245 / 255, 220 / 255].forEach((v, i) => expect(colored.colors[i]).toBeCloseTo(v));
    const heights = colorPoints(
      new Float32Array([0, 0, -1, 0, 0, 1, 0, 0, 3]),
      undefined,
      undefined,
      {
        ...legacy,
        colorBy: 'height',
        height_min_m: -1,
        height_max_m: 3,
      },
    );
    [0.14, 0.46, 1, 0.12, 0.88, 0.75, 1, 0.98, 0.35].forEach((v, i) =>
      expect(heights.colors[i]).toBeCloseTo(v),
    );
    material.dispose();
  });

  it('keeps RViz pixel colors independent of the enclosing scene output encoding', () => {
    const material = pointMaterial({ ...style(), size_mode: 'pixels' }) as THREE.PointsMaterial;
    const rvizShader = { fragmentShader: '#include <colorspace_fragment>' } as any;
    material.onBeforeCompile(rvizShader, null as any);
    expect(rvizShader.fragmentShader).toBe('');
    updatePointMaterial(material, { ...style(), color_transformer: 'legacy' });
    const legacyShader = { fragmentShader: '#include <colorspace_fragment>' } as any;
    material.onBeforeCompile(legacyShader, null as any);
    expect(legacyShader.fragmentShader).toContain('colorspace_fragment');
    material.dispose();
  });
});

function xyzCloud(): Cloud {
  const data = new Uint8Array(positions.buffer.slice(0));
  return {
    data,
    width: 3,
    height: 1,
    point_step: 12,
    row_step: 36,
    is_bigendian: false,
    fields: ['x', 'y', 'z'].map((name, i) => ({ name, offset: i * 4, count: 1, datatype: 7 })),
  };
}

describe('RViz point colors', () => {
  it('keeps missing intensity white and reads only the requested channel', () => {
    const decoded = decodeCloudChannels(xyzCloud(), 50000, 'intensity', true);
    expect(decoded.intensity).toBeUndefined();
    const colored = colorPoints(decoded.positions, decoded.intensity, undefined, style());
    expect([...colored.colors]).toEqual(Array(9).fill(1));
    expect(colored.legend).toBeUndefined();
    expect(colored.warnings[0]).toContain('intensity');
    const automatic = colorPoints(decoded.positions, undefined, undefined, {
      ...style(),
      colorBy: 'auto',
    });
    expect([...automatic.colors]).toEqual(Array(9).fill(1));
    expect([...decodeCloudChannels(xyzCloud(), 50000, 'z', true).intensity!]).toEqual([0, 3, 4]);
  });

  it('uses all extrema and the RViz red to violet rainbow including equal intensities', () => {
    expect(fullRange([0, 1, 10000])).toEqual([0, 10000]);
    expect(rvizRainbow(1)).toEqual([1, 0, 0]);
    expect(rvizRainbow(0)).toEqual([1, 0, 1]);
    const colored = colorPoints(positions, new Float32Array([0, 50, 100]), undefined, style());
    expect([...colored.colors.slice(0, 3)]).toEqual([1, 0, 0]);
    expect([...colored.colors.slice(6)]).toEqual([1, 0, 1]);
    expect(colored.legend).toMatchObject({ min: 0, max: 100 });
    expect(colored.legend!.css).toContain('rgb(255,0,0) 0%');
    const equal = colorPoints(positions, new Float32Array([5, 5, 5]), undefined, style());
    expect([...equal.colors]).toEqual([1, 0, 0, 1, 0, 0, 1, 0, 0]);
    const reversed = colorPoints(positions, new Float32Array([0, 50, 100]), undefined, {
      ...style(),
      invert_rainbow: true,
    });
    expect([...reversed.colors.slice(0, 3)]).toEqual([1, 0, 1]);
  });

  it('uses configured endpoints and per-frame TF for AxisColor', () => {
    const colored = colorPoints(positions, new Float32Array([0, 5, 10]), undefined, {
      ...style(),
      auto_bounds: false,
      intensity_min: 0,
      intensity_max: 10,
      rainbow: false,
      min_color: '#000000',
      max_color: '#ffffff',
    });
    expect([...colored.colors]).toEqual([0, 0, 0, 0.5, 0.5, 0.5, 1, 1, 1]);
    const axis = colorPoints(
      positions,
      undefined,
      undefined,
      { ...style(), colorBy: 'height' },
      {
        translation: { x: 0, y: 0, z: 10 },
        rotation: { x: 0, y: 0, z: 0, w: 1 },
      },
    );
    expect(axis.legend).toMatchObject({ min: 10, max: 14 });
    expect([...axis.colors.slice(0, 3)]).toEqual([1, 0, 0]);
  });
});

describe('RViz map palette', () => {
  it('preserves every grayscale and reserved value including signed byte conversion', () => {
    const values = [0, 1, 50, 91, 100, 101, 127, -128, -2, -1];
    const pixels = mapPixels(values, 'map');
    const rgba = (i: number) => [...pixels.slice(i * 4, i * 4 + 4)];
    expect(rgba(0)).toEqual([255, 255, 255, 255]);
    expect(rgba(1)).toEqual([253, 253, 253, 255]);
    expect(rgba(2)).toEqual([128, 128, 128, 255]);
    expect(rgba(3)).toEqual([23, 23, 23, 255]);
    expect(rgba(4)).toEqual([0, 0, 0, 255]);
    expect(rgba(5)).toEqual([0, 255, 0, 255]);
    expect(rgba(6)).toEqual([0, 255, 0, 255]);
    expect(rgba(7)).toEqual([255, 0, 0, 255]);
    expect(rgba(8)).toEqual([255, 255, 0, 255]);
    expect(rgba(9)).toEqual([112, 137, 134, 255]);
    expect(mapPixels(values, 'esdf')).toEqual(pixels);
  });
});

describe('RViz Flat Squares history', () => {
  it('keeps RViz point size in physical pixels at DPR 2 and after style changes', () => {
    const pixels = { ...style(), size_mode: 'pixels' as const, size_pixels: 2 };
    const material = pointMaterial(pixels) as THREE.PointsMaterial;
    setPointPixelRatio(material, 2);
    expect(material.size * 2).toBe(2);
    const version = material.version;
    setPointPixelRatio(material, 2);
    updatePointMaterial(material, pixels);
    expect(material.size * 2).toBe(2);
    expect(material.version).toBe(version);
    updatePointMaterial(material, { ...pixels, size_pixels: 3 });
    expect(material.size * 2).toBe(3);
    setPointPixelRatio(material, 1);
    expect(material.size).toBe(3);
    material.dispose();
  });

  it('uses instanced meter quads and per-object camera position with shared material', () => {
    const flat = {
      ...style(),
      colorBy: 'flat' as const,
      color: '#003b9b',
      size_mode: 'meters' as const,
      size: 0.05,
    };
    const built = makeCloud(xyzCloud(), flat);
    const object = built.object as THREE.Mesh<THREE.InstancedBufferGeometry, THREE.ShaderMaterial>;
    expect(object.isMesh).toBe(true);
    expect(object.geometry.instanceCount).toBe(3);
    expect(object.geometry.getAttribute('corner').count).toBe(4);
    expect(object.geometry.boundingBox!.max.toArray()).toEqual([2, 3, 4]);
    expect(object.material.uniforms.pointSize.value).toBe(0.05);
    expect(object.userData).toMatchObject({ pointCloud: true, pointCount: 3 });
    const camera = new THREE.PerspectiveCamera();
    camera.position.set(0, 0, 10);
    object.position.set(0, 0, 2);
    object.onBeforeRender(
      null as any,
      new THREE.Scene(),
      camera,
      object.geometry,
      object.material,
      null as any,
    );
    expect(object.material.uniforms.localCameraPosition.value.toArray()).toEqual([0, 0, 8]);
    object.geometry.dispose();
    object.material.dispose();
  });

  it('preserves frame TF, bounds and lifetime when changing meter quads to pixels', () => {
    const flat = {
      ...style(),
      colorBy: 'flat' as const,
      size_mode: 'meters' as const,
      size: 0.05,
      decay_seconds: 1,
    };
    const history = new CloudHistory(flat);
    const frame: Display = {
      kind: 'display',
      topic: '/xyz',
      type: 'PointCloud2',
      frame: 'map',
      received_at: 0,
      localTime: 0,
      message: xyzCloud(),
      transform: { translation: { x: 1, y: 2, z: 3 }, rotation: { x: 0, y: 0, z: 0, w: 1 } },
    };
    history.push(frame, 0);
    const original = history.group.children[0];
    expect(original).toBeInstanceOf(THREE.Mesh);
    history.setStyle({ ...flat, size_mode: 'pixels', size_pixels: 2 }, 100);
    expect(history.group.children[0]).toBeInstanceOf(THREE.Points);
    expect(history.group.children[0].position.toArray()).toEqual([1, 2, 3]);
    expect(history.info(100)).toMatchObject({ count: 3, history_frames: 1, scene_count: 1 });
    history.expire(1000);
    expect(history.info(1000).count).toBe(0);
    history.dispose();
    const empty = createCloudObject(0, pointMaterial(flat));
    expect((empty.geometry as THREE.InstancedBufferGeometry).instanceCount).toBe(0);
    empty.geometry.dispose();
    empty.material.dispose();
  });
});
