// 显示数据接收年龄：原服务器年龄加浏览器本地经过时间。

import type { Display } from './types';

// 缓存重发保留服务器原样本年龄，重连后不会显示为刚收到的新帧。

// 服务器接收年龄加上 performance.now 与本地收信时刻的差，返回经过的秒数；没有信封时不报年龄。
export function displayAge(display?: Display, now = performance.now()): number | undefined {
  if (!display || display.localTime === undefined) return undefined;
  return Math.max(0, display.age_seconds ?? 0) + Math.max(0, now - display.localTime) / 1000;
}

// 按秒、分钟或小时向下取整显示接收年龄，未收到信封时显示等待状态。
export function ageText(age?: number): string {
  if (age === undefined) return '等待数据';
  if (age < 1) return '刚刚接收';
  if (age < 60) return Math.floor(age) + ' 秒前接收';
  if (age < 3600) return Math.floor(age / 60) + ' 分钟前接收';
  return Math.floor(age / 3600) + ' 小时前接收';
}
