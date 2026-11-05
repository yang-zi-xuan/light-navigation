// 目标草稿编辑与单次发布；发布回执只说明 Topic 发送。

import { useEffect, useRef, useState } from 'react';
import { post, requestId } from '../api/client';
import type { Config, Goal } from '../api/types';
import Icon from './Icon';

type Props = {
  config?: Config;
  goal?: Goal;
  connected: boolean;
  picking: boolean;
  onGoal: (goal: Goal) => void;
  onPick: () => void;
  onError: (text: string) => void;
  onPublished: (text: string) => void;
};

// 编辑地图目标草稿；连接、profile 开关与提交状态共同决定发布按钮是否可用。
export default function GoalPanel({
  config,
  goal,
  connected,
  picking,
  onGoal,
  onPick,
  onError,
  onPublished,
}: Props) {
  const [published, setPublished] = useState(false),
    [busy, setBusy] = useState(false);
  const currentGoal = useRef(goal);
  currentGoal.current = goal;
  // 位置或朝向草稿改变后清除已发布标记，允许把新草稿作为另一条请求提交。
  useEffect(() => setPublished(false), [goal]);

  // 点击后置 busy 防止并发提交，生成新 request_id；202 回执后记录 published，失败则显示具体错误。
  const publish = async () => {
    if (!goal || busy || goal.yawConfirmed !== true) return;
    setBusy(true);
    const id = requestId();
    try {
      await post('/goals', { ...goal, request_id: id });
      if (currentGoal.current === goal) setPublished(true);
      onPublished('目标已发布到 ' + config?.goals.topic + '，发布回执仅表示消息发送。');
    } catch (error) {
      onError((error as Error).message);
    } finally {
      setBusy(false);
    }
  };

  // 把输入文本转为有限数值；x/y 仍为米，yaw 按 π/180 从界面角度换算成弧度再写回草稿。
  const update = (key: 'x' | 'y' | 'yaw', value: string) => {
    if (!value.trim()) return;
    const number = Number(value);
    if (goal && Number.isFinite(number))
      onGoal({
        ...goal,
        [key]: key === 'yaw' ? (number * Math.PI) / 180 : number,
        yawConfirmed: key === 'yaw' ? true : goal.yawConfirmed,
      });
  };
  return (
    <div className="panel-section goal-panel">
      <div className="section-title">
        <h2>目标点</h2>
        <span className="small-note">{config?.goals.frame || config?.fixed_frame}</span>
      </div>
      <p className="hint">点击选择位置，拖动设置到达朝向。朝向仅用于停止区域内的最终对齐。</p>
      {!goal ? (
        <div className="goal-empty">
          <Icon name="target" size={32} />
          <p>{picking ? '点击地图选取目标位置' : '尚未选择目标点'}</p>
          <button className="button primary" onClick={onPick}>
            从地图选点
          </button>
          <button
            className="button"
            onClick={() =>
              onGoal({
                x: 0,
                y: 0,
                z: 0,
                yaw: 0,
                frame: config?.fixed_frame || 'map',
                yawConfirmed: false,
              })
            }
          >
            输入坐标
          </button>
        </div>
      ) : (
        <>
          <div className="goal-coordinates">
            {(['x', 'y', 'yaw'] as const).map((key) => (
              <label className="field" key={key}>
                <span>{key === 'yaw' ? '朝向 (°)' : key.toUpperCase() + ' (m)'}</span>
                <input
                  type="number"
                  step={key === 'yaw' ? 1 : 0.1}
                  aria-label={key === 'yaw' ? '目标朝向' : '目标 ' + key.toUpperCase()}
                  value={Number(
                    (key === 'yaw' ? (goal.yaw * 180) / Math.PI : goal[key]).toFixed(3),
                  )}
                  onChange={(e) => update(key, e.target.value)}
                />
              </label>
            ))}
          </div>
          {goal.yawConfirmed !== true && (
            <div className="notice">
              请设置到达朝向，或确认使用上方显示的角度。
              <button
                className="button full"
                onClick={() => onGoal({ ...goal, yawConfirmed: true })}
              >
                确认当前朝向
              </button>
            </div>
          )}
          <dl className="detail-list">
            <div>
              <dt>目标话题</dt>
              <dd>{config?.goals.topic}</dd>
            </div>
            <div>
              <dt>坐标系</dt>
              <dd>{goal.frame}</dd>
            </div>
          </dl>
          {!config?.goals.consumes_yaw && (
            <p className="hint">当前导航接口只使用位置，朝向用于目标显示。</p>
          )}
          <button
            className="button primary full"
            disabled={
              !connected ||
              !config?.goals.enabled ||
              busy ||
              published ||
              goal.yawConfirmed !== true
            }
            onClick={publish}
          >
            <Icon name={published ? 'check' : 'target'} size={16} />
            {published ? '目标已发布' : busy ? '正在发布' : '发布目标'}
          </button>
          <button
            className="button full"
            onClick={() => {
              setPublished(false);
              onPick();
            }}
          >
            重新选点
          </button>
        </>
      )}
      {!config?.goals.enabled && (
        <p className="notice">
          目标发布未启用。{config?.goals.reason || '需核验当前导航启动配置与目标接口。'}
        </p>
      )}
    </div>
  );
}
