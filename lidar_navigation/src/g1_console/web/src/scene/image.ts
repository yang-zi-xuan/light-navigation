// 图像消息解码：把 sensor_msgs/Image 与 CompressedImage 转成可绘制的像素或位图。

import { bytesFrom } from './decode';

export type RawImage = {
  width: number;
  height: number;
  encoding: string;
  step: number; // 每行字节数，可大于 width 乘像素字节数。
  is_bigendian?: boolean | number;
  data: string | number[];
};

export type CompressedImage = { format: string; data: string | number[] };

// 逐行读取 step 对应的字节并转换为 RGBA；返回像素与解码方式说明，不支持的编码抛出明确错误。
export function decodeRawImage(image: RawImage): {
  rgba: Uint8ClampedArray<ArrayBuffer>;
  note: string;
} {
  const { width, height, step } = image;
  if (!(width > 0 && height > 0 && step > 0)) throw new Error('图像尺寸或行跨度不合法');
  const bytes = bytesFrom(image.data);
  if (bytes.length < step * height) throw new Error('图像字节数不足');
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const little = !image.is_bigendian;
  const rgba = new Uint8ClampedArray(new ArrayBuffer(width * height * 4));
  const encoding = image.encoding.toLowerCase();
  const channels: Record<string, number> = {
    rgb8: 3,
    bgr8: 3,
    rgba8: 4,
    bgra8: 4,
    mono8: 1,
    '8uc1': 1,
  };

  if (encoding in channels) {
    const n = channels[encoding];
    // 红蓝通道在 rgb 与 bgr 编码中的字节偏移；单通道图像三个分量都取同一字节。
    const r = n === 1 ? 0 : encoding.startsWith('rgb') ? 0 : 2;
    const g = n === 1 ? 0 : 1;
    const b = n === 1 ? 0 : encoding.startsWith('rgb') ? 2 : 0;
    // 逐像素直接写入目标数组，避免 640×480 图像在每个像素上创建临时数组。
    for (let y = 0; y < height; y++)
      for (let x = 0; x < width; x++) {
        const src = y * step + x * n,
          dst = (y * width + x) * 4;
        rgba[dst] = bytes[src + r];
        rgba[dst + 1] = bytes[src + g];
        rgba[dst + 2] = bytes[src + b];
        rgba[dst + 3] = n === 4 ? bytes[src + 3] : 255;
      }
    return { rgba, note: encoding };
  }

  // 16 位整数与 32 位浮点单通道按有效值范围线性拉伸到灰度，0、NaN 与 inf 显示为黑色。
  const depth16 = encoding === 'mono16' || encoding === '16uc1';
  const float32 = encoding === '32fc1';
  if (!depth16 && !float32) throw new Error('暂不支持的图像编码 ' + image.encoding);
  const size = depth16 ? 2 : 4;
  const values = new Float32Array(width * height);
  let lo = Infinity,
    hi = -Infinity;
  for (let y = 0; y < height; y++)
    for (let x = 0; x < width; x++) {
      const at = y * step + x * size;
      const value = depth16 ? view.getUint16(at, little) : view.getFloat32(at, little);
      values[y * width + x] = value;
      if (Number.isFinite(value) && value > 0) {
        lo = Math.min(lo, value);
        hi = Math.max(hi, value);
      }
    }
  const span = hi > lo ? hi - lo : 1;
  values.forEach((value, index) => {
    const valid = Number.isFinite(value) && value > 0;
    const gray = valid ? 40 + ((value - lo) / span) * 215 : 0;
    rgba.set([gray, gray, gray, 255], index * 4);
  });
  return {
    rgba,
    note:
      encoding +
      ' 范围 ' +
      (Number.isFinite(lo) ? lo.toFixed(2) + ' 到 ' + hi.toFixed(2) : '无有效值'),
  };
}

// 把 CompressedImage 的字节包装成带 MIME 的 Blob，由 img 元素解码；只支持 jpeg 与 png，压缩深度图明确拒绝。
export function compressedBlob(image: CompressedImage): Blob {
  const format = image.format.toLowerCase();
  if (format.includes('compresseddepth')) throw new Error('暂不支持 compressedDepth 图像');
  const mime = format.includes('png')
    ? 'image/png'
    : format.includes('jpeg') || format.includes('jpg')
      ? 'image/jpeg'
      : '';
  if (!mime) throw new Error('暂不支持的压缩图像格式 ' + image.format);
  return new Blob([bytesFrom(image.data)], { type: mime });
}
