// 按数据配置隔离浏览器显示偏好，话题或坐标系变化后采用新配置的默认值。

import type { Config } from './types';

// 排序后生成稳定键；图层顺序调整不丢失偏好，数据来源变化不会继承旧显隐与样式。
export function preferenceScope(config: Config): string {
  return encodeURIComponent(
    JSON.stringify([
      config.profile_id || config.mode,
      config.fixed_frame,
      config.layers
        .map((layer) => [layer.id, layer.topic, layer.type, layer.encoding || ''])
        .sort((a, b) => JSON.stringify(a).localeCompare(JSON.stringify(b))),
    ]),
  );
}

// 仅布尔覆盖可改变配置默认值；无效或其他图层的存储项不会影响显示。
export function visibleLayerIds(config: Config, saved: Record<string, unknown> = {}) {
  return config.layers
    .filter((layer) =>
      typeof saved[layer.id] === 'boolean' ? saved[layer.id] : layer.default_visible !== false,
    )
    .map((layer) => layer.id);
}

// 读取当前配置下的可见集合；浏览器禁用存储时直接使用 profile 默认图层。
export function loadVisibility(config: Config): Set<string> {
  try {
    const value = JSON.parse(
      localStorage.getItem('g1.console.layerVisible.v2.' + preferenceScope(config)) || '{}',
    );
    return new Set(visibleLayerIds(config, value && typeof value === 'object' ? value : {}));
  } catch {
    return new Set(visibleLayerIds(config));
  }
}

// 将完整显隐集合保存在当前配置作用域，其他配置的偏好保持独立。
export function saveVisibility(config: Config, visible: Set<string>) {
  try {
    localStorage.setItem(
      'g1.console.layerVisible.v2.' + preferenceScope(config),
      JSON.stringify(
        Object.fromEntries(config.layers.map((layer) => [layer.id, visible.has(layer.id)])),
      ),
    );
  } catch {
    /* 存储不可用时保持当前页面的显示选择。 */
  }
}
