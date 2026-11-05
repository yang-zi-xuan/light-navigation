// 序列的显示名称：话题最后一段加字段路径，便于在图例中区分来源。

import type { SeriesDef } from './plotLayout';

// 取话题最后一段与字段路径，例如 /livox/imu 的 angular_velocity.z 显示为 imu: angular_velocity.z。
export function seriesLabel(series: SeriesDef): string {
  const tail = series.topic.split('/').filter(Boolean).pop() ?? series.topic;
  return tail + ': ' + series.path;
}
