import { useEffect, useState } from 'react';
import type { Config } from './types';

// 浏览器后台和非工作台页面不消费场景流；导航文本面板仍消费其实际显示的状态。
export function displayDemand(config: Config | undefined, visible: Set<string>, active: boolean) {
  if (!active || !config) return [];
  return config.layers
    .filter(
      (layer) =>
        visible.has(layer.id) ||
        (layer.view === 'map' &&
          ['forward_controller_status', 'relative_goal_result'].includes(layer.id)),
    )
    .map((layer) => layer.id);
}

export function usePageVisible() {
  const [visible, setVisible] = useState(!document.hidden);
  useEffect(() => {
    const update = () => setVisible(!document.hidden);
    document.addEventListener('visibilitychange', update);
    return () => document.removeEventListener('visibilitychange', update);
  }, []);
  return visible;
}
