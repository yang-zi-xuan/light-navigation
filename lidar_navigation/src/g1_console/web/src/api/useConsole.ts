// 页面会话与只读数据订阅；短时断连保留显示、曲线与各层接收计数。

import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { PlotStore } from '../plot/plotStore';
import { activateSession, connectSession, get, streamUrl } from './client';
import type { Config, Display, QueueSummary } from './types';
import { DisplayBuffer } from './displayBuffer';
import { ClockSync } from './clockSync';
import { decodeStreamPacket } from './streamPacket';

// 建立同源页面会话，取得数据配置，再连接只读遥测流。
export function useConsole() {
  const [config, setConfig] = useState<Config>();
  const [displays, setDisplays] = useState<Map<string, Display>>(new Map());
  const [connected, setConnected] = useState(false);
  const [sessionId, setSessionId] = useState('');
  const [queue, setQueue] = useState<QueueSummary | null>(null);
  const queueText = useRef('');
  const [error, setError] = useState('');
  const [epoch, setEpoch] = useState(0);
  const plotStore = useMemo(() => new PlotStore(), []);
  // 切回旧视图时缓存帧仍参与场景初始化，接收计数必须连续以保持历史去重有效。
  const pending = useMemo(() => new DisplayBuffer(), []);
  const activeSocket = useRef<WebSocket | undefined>(undefined);
  const requestedLayers = useRef<string[]>([]);
  const setLayers = useCallback((layerIds: string[]) => {
    requestedLayers.current = layerIds;
    const socket = activeSocket.current;
    if (socket?.readyState === WebSocket.OPEN)
      socket.send(JSON.stringify({ kind: 'display_layers', layer_ids: layerIds }));
  }, []);

  useEffect(() => {
    // StrictMode 或卸载后，旧会话的异步结果不能更新当前页面。
    let alive = true;
    let socket: WebSocket | undefined;
    let retry: ReturnType<typeof setTimeout>;
    let frame = 0;
    const start = async () => {
      try {
        setConnected(false);
        pending.clear(false);
        cancelAnimationFrame(frame);
        frame = 0;
        const session = await connectSession();
        if (!alive) return;
        activateSession(session);
        setSessionId(session.page_id);
        const nextConfig = await get<Config>('/config');
        const clock = new ClockSync();
        for (let i = 0; i < 3 && alive; i++) {
          const startMs = performance.now();
          const remote = await get<{ monotonic_seconds: number }>('/clock');
          clock.sample(startMs, performance.now(), remote.monotonic_seconds);
        }
        if (!alive) return;
        setConfig((old) => (JSON.stringify(old) === JSON.stringify(nextConfig) ? old : nextConfig));
        socket = new WebSocket(streamUrl());
        activeSocket.current = socket;
        socket.binaryType = 'arraybuffer';
        socket.onopen = () => {
          if (!alive) return;
          socket?.send(
            JSON.stringify({ kind: 'display_layers', layer_ids: requestedLayers.current }),
          );
          setConnected(true);
          setError('');
        };
        socket.onmessage = (event) => {
          if (!alive) return;
          try {
            const packet = decodeStreamPacket(event.data);
            for (const data of packet.kind === 'display_batch' ? packet.displays : [packet]) {
              // 同批次点云逐帧保存，防止 React 合并更新丢失历史输入。
              if (data.kind === 'display') {
                const now = performance.now();
                data.age_seconds = clock.age(now, data.received_at, data.age_seconds);
                data.clock_uncertainty_seconds = clock.uncertaintyMs / 1000;
                pending.ingest(data, now);
                if (!frame)
                  frame = requestAnimationFrame(() => {
                    frame = 0;
                    if (!alive) return;
                    const updates = pending.flush();
                    setDisplays((old) => new Map([...old, ...updates]));
                  });
              }
              if (data.kind === 'plot') plotStore.ingest(data);
              if (data.kind === 'state') {
                // 状态包约每秒一次；队列摘要未变化时不触发重新渲染。
                const summary: QueueSummary | null = data.state?.queue ?? null;
                const text = JSON.stringify(summary);
                if (text !== queueText.current) {
                  queueText.current = text;
                  setQueue(summary);
                }
              }
            }
          } catch {
            setError('收到无法解析的数据');
          }
        };
        socket.onclose = () => {
          if (!alive) return;
          setConnected(false);
          pending.clear(false);
          setError('网页连接已断开，正在重新连接');
          retry = setTimeout(start, 2000);
        };
      } catch (err) {
        if (!alive) return;
        setConnected(false);
        setError((err as Error).message);
        retry = setTimeout(start, 3000);
      }
    };
    void start();
    return () => {
      alive = false;
      socket?.close();
      if (activeSocket.current === socket) activeSocket.current = undefined;
      clearTimeout(retry);
      cancelAnimationFrame(frame);
    };
  }, [epoch, pending, plotStore]);

  // 只确认本连接实际提交的帧；短时断连保留场景与相机，历史继续按时间过期。
  useEffect(() => {
    const sequence = pending.consume(displays);
    const socket = activeSocket.current;
    if (sequence && socket?.readyState === WebSocket.OPEN)
      socket.send(JSON.stringify({ kind: 'display_ack', sequence }));
  }, [displays, pending]);

  return {
    plotStore,
    config,
    displays,
    connected,
    sessionId,
    queue,
    error,
    setLayers,
    reconnect: () => setEpoch((old) => old + 1),
  };
}
