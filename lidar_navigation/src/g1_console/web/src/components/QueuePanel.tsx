// 中间点与终点队列编辑；回执 accepted 只表示队列接受了该次编辑，不表示已到达。

import { useState } from 'react';
import { ApiError, post, requestId } from '../api/client';
import {
  canAddIntermediate,
  nextWaypointId,
  queueBody,
  queueReason,
  queueRoute,
  queueStatusText,
  type QueueOperation,
} from '../api/queue';
import type { Config, Goal, QueueSummary } from '../api/types';

type Props = {
  config?: Config;
  goal?: Goal;
  queue?: QueueSummary | null;
  connected: boolean;
  onClearDraft: () => void;
  onError: (text: string) => void;
  onInfo: (text: string) => void;
};

type Reply = { accepted: boolean; reason: string };

// 队列面板：草稿经确认后可加入为中间点或设为终点，已有路点可按编号删除或整体清空。
export default function QueuePanel({
  config,
  goal,
  queue,
  connected,
  onClearDraft,
  onError,
  onInfo,
}: Props) {
  const [busy, setBusy] = useState(false);
  const settings = config?.goals.queue;
  if (!settings?.enabled) return null;
  const state = queue?.state;
  const route = queueRoute(state);
  const ready = connected && queue?.service_ready === true && !busy;
  const draftReady = goal?.yawConfirmed === true;

  // 提交一次队列编辑；失败时显示服务端原因，成功后按需清除地图草稿以便继续选点。
  const send = async (
    operation: QueueOperation,
    options: { waypointId?: string; ids?: string[] } = {},
    consumesDraft = false,
  ) => {
    setBusy(true);
    try {
      const reply = await post<Reply>(
        '/queue',
        queueBody(operation, requestId(), { goal, ...options }),
      );
      onInfo(queueReason(reply.reason) || '队列已更新');
      if (consumesDraft) onClearDraft();
    } catch (error) {
      const text =
        error instanceof ApiError && error.status === 409
          ? '队列拒绝：' + queueReason(error.message)
          : (error as Error).message;
      onError(text);
    } finally {
      setBusy(false);
    }
  };

  return (
    <div className="panel-section queue-panel">
      <div className="section-title">
        <h2>路线队列</h2>
        <span className="small-note">
          {queue?.service_ready ? '队列服务就绪' : '队列服务未就绪'}
        </span>
      </div>
      <p className="hint">
        先在目标点面板选点并确认朝向，再加入为中间点或设为终点。最多 {settings.max_intermediates}{' '}
        个中间点，到达后自动前往下一项；发布单目标会替换整个队列。
      </p>
      <div className="queue-actions">
        <button
          className="button"
          disabled={!ready || !draftReady || !canAddIntermediate(state, settings.max_intermediates)}
          onClick={() => send('add_intermediate', { waypointId: nextWaypointId('P', state) }, true)}
        >
          加入中间点
        </button>
        <button
          className="button primary"
          disabled={!ready || !draftReady}
          onClick={() => send('set_final', { waypointId: nextWaypointId('F', state) }, true)}
        >
          {state?.final ? '替换终点' : '设为终点并开始'}
        </button>
      </div>
      <p className="queue-status" role="status">
        {queueStatusText(state)}
      </p>
      {route.length > 0 && (
        <ol className="queue-list" aria-label="路线队列">
          {route.map((item, index) => {
            const isFinal = state?.final?.id === item.id;
            return (
              <li key={item.id} className={item.id === state?.active_id ? 'active' : ''}>
                <span className="queue-index">{isFinal ? '终' : index + 1}</span>
                <span className="queue-point">
                  <b>{item.id}</b>
                  <small>
                    ({item.x.toFixed(1)}, {item.y.toFixed(1)}) m
                    {item.id === state?.active_id ? ' · 执行中' : ''}
                  </small>
                </span>
                <button
                  className="button compact"
                  aria-label={'删除 ' + item.id}
                  disabled={!ready}
                  onClick={() => send('remove', { ids: [item.id] })}
                >
                  删除
                </button>
              </li>
            );
          })}
        </ol>
      )}
      <button
        className="button full"
        disabled={!ready || !route.length}
        onClick={() => send('clear')}
      >
        清空队列并取消执行
      </button>
      {state?.reason && <p className="small-note">最近事件：{queueReason(state.reason)}</p>}
    </div>
  );
}
