// 场景内的图像面板：显示 Image 与 CompressedImage 图层，与三维视图互不遮挡操作。

import { useEffect, useRef, useState } from 'react';
import { compressedBlob, decodeRawImage } from '../scene/image';
import { displayAge, ageText } from '../api/displayAge';
import { displayFor } from '../api/displayFor';
import { shortType } from '../scene/layerKinds';
import Icon from './Icon';
import type { Display, Layer } from '../api/types';

type Props = {
  layers: Layer[]; // 只含图像类图层。
  displays: Map<string, Display>;
  visible: Set<string>;
  now: number; // 父组件每秒更新的 performance.now，驱动接收年龄刷新。
};

// 显示可见图像图层中选中的一路；多路时用标签切换，支持收起和放大。
export default function ImageDock({ layers, displays, visible, now }: Props) {
  const shown = layers.filter((layer) => visible.has(layer.id));
  const [selected, setSelected] = useState(''),
    [collapsed, setCollapsed] = useState(false),
    [large, setLarge] = useState(false),
    [error, setError] = useState(''),
    [note, setNote] = useState('');
  // 图像先画到脱离 DOM 的画布，再转成 Blob 地址交给 img 显示；
  // 显示用的 canvas 叠在 WebGL 之上会在软件合成中留下残影，img 没有这个问题。
  const [src, setSrc] = useState('');
  const work = useRef<HTMLCanvasElement | null>(null);
  const current = useRef(''); // 当前显示图像的 Blob 地址，更新和卸载时释放。
  const layer = shown.find((item) => item.id === selected) ?? shown[0];
  const display = layer ? displayFor(displays, layer) : undefined;

  useEffect(() => {
    // 数据变化时重新解码；alive 令牌丢弃过期结果，避免旧帧覆盖新帧。
    if (!display || collapsed || !layer) return;
    let alive = true;
    // 发布新的 Blob 地址，并释放上一张图像占用的地址。
    const publish = (blob: Blob | null, text: string) => {
      if (!alive || !blob) return;
      const url = URL.createObjectURL(blob);
      if (current.current) URL.revokeObjectURL(current.current);
      current.current = url;
      setSrc(url);
      setNote(text);
    };
    try {
      if (display.error) throw new Error(display.error);
      if (!display.message) throw new Error('缺少图像消息体');
      const message = display.message as any;
      if (shortType(display.type) === 'CompressedImage') {
        publish(compressedBlob(message), message.format);
      } else {
        const { rgba, note: text } = decodeRawImage(message);
        const target = (work.current ??= document.createElement('canvas'));
        target.width = message.width;
        target.height = message.height;
        target
          .getContext('2d', { willReadFrequently: true })!
          .putImageData(new ImageData(rgba, message.width, message.height), 0, 0);
        target.toBlob((blob) => publish(blob, text), 'image/png');
      }
      setError('');
    } catch (e) {
      setError((e as Error).message);
    }
    return () => {
      alive = false;
    };
  }, [display, collapsed, layer]);

  // 卸载时释放最后一张图像的 Blob 地址。
  useEffect(() => () => URL.revokeObjectURL(current.current), []);

  if (!shown.length) return null;
  const age = displayAge(display, now);
  return (
    <section className={'image-dock' + (large ? ' large' : '') + (collapsed ? ' collapsed' : '')}>
      <header>
        {shown.length > 1 ? (
          <div className="image-tabs" role="tablist" aria-label="图像来源">
            {shown.map((item) => (
              <button
                key={item.id}
                role="tab"
                aria-selected={item.id === layer?.id}
                className={item.id === layer?.id ? 'selected' : ''}
                onClick={() => setSelected(item.id)}
              >
                {item.label}
              </button>
            ))}
          </div>
        ) : (
          <strong>{layer?.label}</strong>
        )}
        <span className="image-meta">
          {display?.rate_hz ? display.rate_hz.toFixed(1) + ' Hz' : ''}
        </span>
        <button
          className="icon-button"
          aria-label={large ? '缩小图像' : '放大图像'}
          title={large ? '缩小' : '放大'}
          onClick={() => setLarge(!large)}
        >
          <Icon name={large ? 'shrink' : 'expand'} size={15} />
        </button>
        <button
          className="icon-button"
          aria-label={collapsed ? '展开图像' : '收起图像'}
          title={collapsed ? '展开' : '收起'}
          onClick={() => setCollapsed(!collapsed)}
        >
          <Icon name={collapsed ? 'up' : 'down'} size={15} />
        </button>
      </header>
      {!collapsed && (
        <div className="image-body">
          {display && src ? (
            <img
              src={src}
              alt={(layer?.label ?? '') + ' 图像'}
              data-testid="image-view"
              onError={() => setError('浏览器无法解码该图像')}
            />
          ) : (
            <p className="image-empty">等待图像数据</p>
          )}
          {error && (
            <p className="image-error" title={error}>
              {error}
            </p>
          )}
          <footer>
            <span>{note}</span>
            <span>{ageText(age)}</span>
          </footer>
        </div>
      )}
    </section>
  );
}
