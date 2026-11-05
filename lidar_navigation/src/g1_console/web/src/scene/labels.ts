// 三维场景中的文字标签：用 canvas 贴图生成始终面向相机的 Sprite。

import * as THREE from 'three';

const FONT = '"Microsoft YaHei", "Noto Sans CJK SC", "Segoe UI", sans-serif';

// 生成一块带半透明底板的文字标签；height 为标签在世界坐标中的高度，单位 m，文本最多取 64 个字符。
export function makeLabel(
  text: string,
  color = '#ffffff',
  height = 0.28,
  background = true,
): THREE.Sprite {
  const content = text.slice(0, 64);
  const scale = 2;
  const canvas = document.createElement('canvas');
  const context = canvas.getContext('2d')!;
  const fontPx = 28 * scale;
  context.font = `600 ${fontPx}px ${FONT}`;
  const width = Math.ceil(context.measureText(content).width) + 16 * scale;
  canvas.width = width;
  canvas.height = fontPx + 12 * scale;
  // 调整画布尺寸会重置上下文状态，字体需要重新设置。
  context.font = `600 ${fontPx}px ${FONT}`;
  context.textBaseline = 'middle';
  if (background) {
    context.fillStyle = 'rgba(16, 28, 40, 0.62)';
    context.fillRect(0, 0, canvas.width, canvas.height);
  }
  context.fillStyle = color;
  context.fillText(content, 8 * scale, canvas.height / 2 + scale);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = background ? THREE.SRGBColorSpace : THREE.LinearSRGBColorSpace;
  const sprite = new THREE.Sprite(
    new THREE.SpriteMaterial({ map: texture, depthTest: !background, transparent: true }),
  );
  sprite.scale.set((height * canvas.width) / canvas.height, height, 1);
  sprite.renderOrder = 20;
  return sprite;
}
