// 中间点队列的请求构造与状态解释；纯函数，便于在不启动 ROS 时检查。

import type { Goal, QueueState, QueueWaypoint } from './types';

export type QueueOperation = 'add_intermediate' | 'set_final' | 'remove' | 'clear';

// 队列服务返回的原因码对应的界面文字；未知原因码原样显示，避免丢失服务端信息。
const REASONS: Record<string, string> = {
  intermediate_added: '已加入中间点',
  final_set: '已设置终点，开始执行',
  removed: '已删除',
  cleared: '已清空队列',
  goal_reached: '已到达目标，前往下一项',
  same_direct_goal: '与当前单目标相同，未重复执行',
  single_goal_replaced: '被单目标替换',
  ready: '队列已就绪',
  invalid_waypoint: '路点无效',
  invalid_orientation: '朝向无效',
  wrong_frame: '坐标系不是 map',
  duplicate_id: '路点编号重复',
  intermediate_capacity: '中间点已达上限',
  invalid_ids: '删除编号数量不合法',
  unknown_or_duplicate_id: '编号不存在或重复',
};

export const queueReason = (reason: string | undefined) =>
  reason ? (REASONS[reason] ?? reason) : '';

// 取形如 prefix+n 的最小未占用编号；编号在队列内（含终点）必须唯一，且满足服务端 1 至 64 个标识字符。
export function nextWaypointId(prefix: string, state?: QueueState | null): string {
  const taken = new Set<string>([
    ...(state?.intermediates ?? []).map((item) => item.id),
    ...(state?.final ? [state.final.id] : []),
  ]);
  for (let n = 1; ; n++) if (!taken.has(prefix + n)) return prefix + n;
}

// 起点依次经过全部中间点，最后到终点；没有终点时只有暂存的中间点。
export function queueRoute(state?: QueueState | null): QueueWaypoint[] {
  if (!state) return [];
  return [...state.intermediates, ...(state.final ? [state.final] : [])];
}

export const canAddIntermediate = (state: QueueState | null | undefined, limit: number) =>
  (state?.intermediates.length ?? 0) < limit;

// 构造 POST /queue 的请求体；点位操作使用地图草稿的位置与确认过的朝向。
export function queueBody(
  operation: QueueOperation,
  requestId: string,
  options: { goal?: Goal; waypointId?: string; ids?: string[] } = {},
) {
  const body: Record<string, unknown> = { request_id: requestId, operation };
  if (operation === 'add_intermediate' || operation === 'set_final') {
    const { goal, waypointId } = options;
    if (!goal || goal.yawConfirmed !== true || !waypointId)
      throw new Error('需要先确认目标朝向并指定路点编号');
    Object.assign(body, {
      waypoint_id: waypointId,
      frame: goal.frame,
      x: goal.x,
      y: goal.y,
      z: goal.z,
      yaw: goal.yaw,
    });
  } else if (operation === 'remove') {
    if (!options.ids?.length) throw new Error('需要至少一个路点编号');
    body.ids = options.ids;
  }
  return body;
}

// 队列当前阶段的一句话说明，供面板状态栏显示。
export function queueStatusText(state?: QueueState | null): string {
  if (!state) return '尚未收到队列状态';
  if (state.completed) return '终点已到达，队列完成';
  if (!state.final)
    return state.intermediates.length
      ? '已暂存 ' + state.intermediates.length + ' 个中间点，设置终点后开始执行'
      : '队列为空';
  return state.active_id ? '正在前往 ' + state.active_id : '等待控制器';
}
