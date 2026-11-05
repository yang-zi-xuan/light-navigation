// 真实数据视图的坐标系、图层隔离与显示偏好回归。

import { describe, expect, it } from 'vitest';
import { preferenceScope, visibleLayerIds } from './viewPreferences';
import { selectView } from './viewConfiguration';
import { displayFor } from './displayFor';
import { groupOf, shortType } from '../scene/layerKinds';
import type { Config, Display } from './types';

const config: Config = {
  mode: 'observe',
  profile_id: 'real',
  fixed_frame: 'map',
  title: '真实数据',
  goals: { enabled: false, topic: '/goal_pose', frame: 'map', consumes_yaw: false },
  views: [
    { id: 'raw', title: '原始雷达', description: '原始点云', fixed_frame: 'livox_frame' },
    { id: 'processed', title: '处理点云', description: '高度着色', fixed_frame: 'map' },
    {
      id: 'map',
      title: '二维地图',
      description: '实时地图',
      fixed_frame: 'map',
      scene: {
        background: '#ebebeb',
        grid: { visible: false, color: '#a4a4a4', alpha: 0.5, cell_size_m: 1, cell_count: 15 },
        axes: [{ frame: 'map', length_m: 1.5, radius_m: 0.1 }],
      },
    },
  ],
  layers: [
    {
      id: 'raw_cloud',
      topic: '/livox/lidar',
      type: 'livox_ros_driver2/msg/CustomMsg',
      label: '原始点云',
      view: 'raw',
    },
    {
      id: 'cloud',
      topic: '/cloud_registered',
      type: 'sensor_msgs/msg/PointCloud2',
      label: '配准点云',
      view: 'processed',
      style: { colorBy: 'height' },
    },
    {
      id: 'accumulated',
      topic: '/cloud_accumulated',
      type: 'sensor_msgs/msg/PointCloud2',
      label: '累积点云',
      view: 'processed',
      default_visible: false,
    },
    {
      id: 'esdf',
      topic: '/esdf_map',
      type: 'nav_msgs/msg/OccupancyGrid',
      label: '距离场',
      view: 'map',
    },
  ],
};

describe('independent data views', () => {
  it('selects only the requested data and its real fixed frame', () => {
    const raw = selectView(config, 'raw');
    expect(raw.fixed_frame).toBe('livox_frame');
    expect(raw.layers.map((layer) => layer.topic)).toEqual(['/livox/lidar']);
    const processed = selectView(config, 'processed');
    expect(processed.fixed_frame).toBe('map');
    expect(processed.layers.map((layer) => layer.topic)).toEqual([
      '/cloud_registered',
      '/cloud_accumulated',
    ]);
    expect(processed.layers[0].style?.colorBy).toBe('height');
    expect(selectView(config, 'map').layers.map((layer) => layer.topic)).toEqual(['/esdf_map']);
    expect(selectView(config, 'map').scene?.background).toBe('#ebebeb');
    expect(selectView(config, 'raw').scene).toBeUndefined();
  });

  it('isolates persisted settings by view, frame, topic and encoding', () => {
    const selected = selectView(config, 'processed');
    expect(preferenceScope(selected)).not.toBe(preferenceScope(selectView(config, 'raw')));
    expect(preferenceScope(selected)).not.toBe(
      preferenceScope({ ...selected, fixed_frame: 'odom' }),
    );
    expect(preferenceScope(selected)).not.toBe(
      preferenceScope({
        ...selected,
        layers: selected.layers.map((layer) => ({ ...layer, topic: '/other' })),
      }),
    );
    expect(preferenceScope(selected)).toBe(
      preferenceScope({ ...selected, layers: [...selected.layers].reverse() }),
    );
  });

  it('preserves explicit visibility and ignores invalid stored values', () => {
    const selected = selectView(config, 'processed');
    expect(visibleLayerIds(selected)).toEqual(['cloud']);
    expect(visibleLayerIds(selected, { cloud: false, accumulated: true })).toEqual(['accumulated']);
    expect(visibleLayerIds(selected, { cloud: 'false', accumulated: 'true' })).toEqual(['cloud']);
  });

  it('keeps same-topic messages in different coordinate views separate', () => {
    const raw = { layer_id: 'raw_tf', topic: '/tf', frame: 'livox_frame' } as Display;
    const map = { layer_id: 'map_tf', topic: '/tf', frame: 'map' } as Display;
    const displays = new Map([
      ['raw_tf', raw],
      ['map_tf', map],
    ]);
    expect(displayFor(displays, { ...config.layers[0], id: 'raw_tf', topic: '/tf' })).toBe(raw);
    expect(displayFor(displays, { ...config.layers[0], id: 'map_tf', topic: '/tf' })).toBe(map);
    expect(groupOf('livox_ros_driver2/msg/CustomMsg')).toBe('cloud');
    expect(shortType('livox_ros_driver2/msg/CustomMsg')).toBe('PointCloud2');
  });
});
