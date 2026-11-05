// 从服务器的独立视图声明生成当前场景配置，曲线与话题查询保留全局连接。

import type { Config } from './types';

// 一个场景仅接收选中视图的图层和 fixed_frame，存储偏好也使用独立作用域。
export function selectView(config: Config, id: string): Config {
  const view = config.views?.find((item) => item.id === id) || config.views?.[0];
  if (!view) return config;
  return {
    ...config,
    profile_id: (config.profile_id || config.mode) + ':' + view.id,
    fixed_frame: view.fixed_frame,
    title: view.title,
    description: view.description,
    scene: view.scene,
    layers: config.layers.filter((layer) => layer.view === view.id),
  };
}
