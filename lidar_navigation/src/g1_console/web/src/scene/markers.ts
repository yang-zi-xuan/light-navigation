// 消费网关聚合后的 Marker 快照，按每个对象的 TF 与剩余寿命显示。

import * as THREE from 'three';
import { disposeObject } from './threeUtils';
import { markerObject } from './markerObjects';
import type { Display } from '../api/types';

/** 网关已按 ns/id 合并增删；收到新快照时整层替换，快照内各对象仍独立计算寿命。 */

// 把网关全量快照转成图层组，逐项配对 TF 与剩余寿命，已过期对象不创建。
// 没有渲染通路的 Marker 类型只跳过该对象，名称汇总在 group.userData.warnings。
export function makeMarkerSnapshot(display: Display) {
  if (display.error) throw new Error(display.error);
  if (!display.message) throw new Error('缺少 Marker 消息体');
  const group = new THREE.Group();
  const skipped = new Map<string, number>();
  for (const [index, marker] of (display.message.markers ?? []).entries()) {
    // transforms 与 markers 按索引对应；旧信封缺少逐项变换时使用信封公共 transform。
    const transform = display.transforms?.[index] ?? display.transform;
    if (!transform) continue;
    const remaining = display.marker_lifetime_remaining_seconds?.[index];
    if (remaining !== undefined && remaining !== null && remaining <= 0) continue;
    const { object: content, unsupported } = markerObject(marker);
    if (unsupported) {
      skipped.set(unsupported, (skipped.get(unsupported) ?? 0) + 1);
      continue;
    }
    const object = new THREE.Group();
    object.position.copy(transform.translation);
    object.quaternion.copy(transform.rotation);
    // 外组应用 Marker 所在 frame 的 TF，内组应用 Marker.pose，组合后得到固定坐标系几何。
    object.add(content);
    // 服务器给出的剩余秒数换为毫秒，加到信封接收时刻；无限寿命用 Infinity。
    object.userData.expires =
      remaining === undefined || remaining === null
        ? Infinity
        : (display.localTime ?? performance.now()) + remaining * 1000;
    group.add(object);
  }
  group.userData.warnings = [...skipped].map(([name, count]) => `${count} 个${name}标记暂未支持`);
  expireMarkers(group, performance.now());
  return group;
}

// 按浏览器单调毫秒时刻移除过期子组并释放 GPU 资源，不等待下一条 ROS 消息。
export function expireMarkers(group: THREE.Object3D, now: number) {
  for (const child of [...group.children]) {
    if (child.userData.expires !== undefined && child.userData.expires <= now) {
      group.remove(child);
      disposeObject(child);
    }
  }
}
