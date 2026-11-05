// 显示缓存以图层身份区分同话题在不同视图中的 TF 结果。

import type { Display, Layer } from './types';

// 优先按 layer_id 取数据；topic 回退用于没有图层身份的已有消息和解码测试。
export function displayFor(displays: Map<string, Display>, layer: Layer) {
  return displays.get(layer.id) || displays.get(layer.topic);
}
