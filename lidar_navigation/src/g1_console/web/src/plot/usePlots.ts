// 曲线页状态：布局本地保存，并让服务器持有的订阅与布局所需话题保持一致。

import { useCallback, useEffect, useRef, useState } from 'react';
import { get, post } from '../api/client';
import type { PlotTopicInfo } from '../api/types';
import {
  addSeries,
  defaultLayout,
  desiredTopics,
  emptyPanel,
  loadLayout,
  MAX_PANELS,
  removeSeries,
  saveLayout,
  toggleSeries,
  updatePanel,
  type Layout,
  type PanelDef,
} from './plotLayout';
import type { PlotStore } from './plotStore';

const RETRY_MS = 3000; // 话题尚未出现在 ROS 图时重试订阅的间隔。
const INFO_MS = 2000; // 刷新话题频率与年龄的间隔。

// 管理曲线布局与订阅同步；connected 为假时清空持有记录，重连后按布局重新订阅。
export function usePlots(connected: boolean, store: PlotStore, active = true, sessionId = '') {
  const [layout, setLayout] = useState<Layout>(loadLayout);
  const [paused, setPaused] = useState(false);
  const [errors, setErrors] = useState<Record<string, string>>({});
  const [info, setInfo] = useState<Record<string, PlotTopicInfo>>({});
  const held = useRef(new Set<string>());
  const busy = useRef(new Set<string>());
  const uncertain = useRef(new Set<string>());
  const generation = useRef(0);
  const desired = active && !paused ? desiredTopics(layout) : [];
  const desiredKey = desired.join('\n');
  const wantedNow = useRef(new Set(desired));
  wantedNow.current = new Set(desired);
  const retainedTopics = new Set([
    ...layout.panels.flatMap((panel) => panel.series.map((series) => series.topic)),
    ...layout.watching,
  ]);

  useEffect(() => saveLayout(layout), [layout]);

  // 每次连接只维护当前页面身份的持有记录，旧 HTTP 响应不能覆盖新会话。
  useEffect(() => {
    generation.current++;
    held.current.clear();
    busy.current.clear();
    uncertain.current.clear();
  }, [connected, sessionId]);

  // 逐个订阅尚未持有的话题，释放不再需要的话题；单个失败只记录该话题的原因。
  const sync = useCallback(async () => {
    if (!connected) return;
    const lifetime = generation.current;
    const wanted = new Set(desiredKey ? desiredKey.split('\n') : []);
    for (const topic of wanted) {
      if (
        !wantedNow.current.has(topic) ||
        busy.current.has(topic) ||
        (held.current.has(topic) && !uncertain.current.has(topic))
      )
        continue;
      busy.current.add(topic);
      try {
        const result = await post<PlotTopicInfo>('/plots/subscribe', { topic });
        if (lifetime !== generation.current) return;
        held.current.add(topic);
        uncertain.current.delete(topic);
        // 页面在请求途中切走时立即归还订阅，避免等待下一次重试周期。
        if (!wantedNow.current.has(topic)) {
          await post('/plots/unsubscribe', { topic });
          if (lifetime !== generation.current) return;
          held.current.delete(topic);
          continue;
        }
        if (result.fields?.length) store.fields.set(topic, result.fields);
        setErrors((old) => {
          const { [topic]: _removed, ...rest } = old;
          return rest;
        });
      } catch (error) {
        if (lifetime !== generation.current) return;
        uncertain.current.add(topic);
        setErrors((old) => ({ ...old, [topic]: (error as Error).message }));
      } finally {
        if (lifetime === generation.current) busy.current.delete(topic);
      }
    }
    for (const topic of [...held.current]) {
      if (wantedNow.current.has(topic) || busy.current.has(topic)) continue;
      busy.current.add(topic);
      try {
        await post('/plots/unsubscribe', { topic });
        if (lifetime !== generation.current) return;
        held.current.delete(topic);
        uncertain.current.delete(topic);
      } catch (error) {
        if (lifetime !== generation.current) return;
        // 保留持有记录，每3s重试幂等释放；若用户重新需要该话题则确认订阅。
        uncertain.current.add(topic);
        setErrors((old) => ({ ...old, [topic]: (error as Error).message }));
      } finally {
        if (lifetime === generation.current) busy.current.delete(topic);
      }
    }
  }, [connected, desiredKey, store, sessionId]);

  // 离开页面与暂停时保留历史；只有布局删除的话题才清理本地缓存。
  useEffect(() => {
    for (const topic of store.samples.keys()) if (!retainedTopics.has(topic)) store.forget(topic);
  }, [layout, store]);

  useEffect(() => {
    // 断线后服务器已释放本页面持有的话题，重连得到新页面身份，需要重新订阅。
    if (!connected) held.current.clear();
    void sync();
    const timer = setInterval(() => void sync(), RETRY_MS);
    return () => clearInterval(timer);
  }, [connected, sync]);

  useEffect(() => {
    // 周期读取已持有话题的接收频率和年龄，用于字段列表与状态提示。
    if (!connected || !desiredKey) return;
    let alive = true;
    const refresh = async () => {
      try {
        const result = await get<{ topics: PlotTopicInfo[] }>('/plots');
        if (!alive) return;
        setInfo(Object.fromEntries(result.topics.map((item) => [item.topic, item])));
        for (const item of result.topics)
          if (item.fields.length) store.fields.set(item.topic, item.fields);
      } catch {
        /* 下一周期重试 */
      }
    };
    void refresh();
    const timer = setInterval(refresh, INFO_MS);
    return () => {
      alive = false;
      clearInterval(timer);
    };
  }, [connected, desiredKey, store]);

  const actions = {
    add: (topic: string, path: string) =>
      setLayout((old) => addSeries(old, old.active, topic, path)),
    remove: (panelId: string, seriesId: string) =>
      setLayout((old) => removeSeries(old, panelId, seriesId)),
    toggle: (panelId: string, seriesId: string) =>
      setLayout((old) => toggleSeries(old, panelId, seriesId)),
    patch: (panelId: string, patch: Partial<PanelDef>) =>
      setLayout((old) => updatePanel(old, panelId, patch)),
    activate: (panelId: string) => setLayout((old) => ({ ...old, active: panelId })),
    addPanel: () =>
      setLayout((old) => {
        if (old.panels.length >= MAX_PANELS) return old;
        const panel = emptyPanel();
        return { ...old, panels: [...old.panels, panel], active: panel.id };
      }),
    removePanel: (panelId: string) =>
      setLayout((old) => {
        if (old.panels.length <= 1) return updatePanel(old, panelId, { series: [] });
        const panels = old.panels.filter((panel) => panel.id !== panelId);
        return { ...old, panels, active: old.active === panelId ? panels[0].id : old.active };
      }),
    setWindow: (windowSeconds: number) => setLayout((old) => ({ ...old, windowSeconds })),
    watch: (topic: string) =>
      setLayout((old) =>
        old.watching.includes(topic) ? old : { ...old, watching: [...old.watching, topic] },
      ),
    unwatch: (topic: string) =>
      setLayout((old) => ({ ...old, watching: old.watching.filter((item) => item !== topic) })),
    reset: () => setLayout(defaultLayout()),
  };
  return { layout, actions, paused, setPaused, errors, info };
}
