import { describe, expect, it } from 'vitest';
import {
  canAddIntermediate,
  nextWaypointId,
  queueBody,
  queueReason,
  queueRoute,
  queueStatusText,
} from './queue';
import type { Goal, QueueState } from './types';

const point = (id: string, x = 0) => ({ id, x, y: 0, z: 0, yaw: 0 });
const state = (patch: Partial<QueueState> = {}): QueueState => ({
  session_id: 's',
  revision: 1,
  generation: 1,
  active_id: '',
  completed: false,
  reason: '',
  intermediates: [],
  final: null,
  previews: [],
  ...patch,
});
const goal: Goal = { x: 1, y: 2, z: 0, yaw: 0.5, frame: 'map', yawConfirmed: true };

describe('waypoint queue helpers', () => {
  it('picks the smallest unused id across intermediates and the final goal', () => {
    expect(nextWaypointId('P')).toBe('P1');
    const used = state({ intermediates: [point('P1'), point('P3')], final: point('P2') });
    expect(nextWaypointId('P', used)).toBe('P4');
    expect(nextWaypointId('F', used)).toBe('F1');
  });

  it('orders the route as intermediates then the final goal', () => {
    expect(queueRoute(undefined)).toEqual([]);
    const s = state({ intermediates: [point('P1'), point('P2')], final: point('F1') });
    expect(queueRoute(s).map((item) => item.id)).toEqual(['P1', 'P2', 'F1']);
  });

  it('limits intermediates to the configured capacity', () => {
    expect(canAddIntermediate(undefined, 4)).toBe(true);
    const full = state({ intermediates: [point('a'), point('b'), point('c'), point('d')] });
    expect(canAddIntermediate(full, 4)).toBe(false);
  });

  it('builds point requests only from a confirmed draft', () => {
    const body = queueBody('add_intermediate', 'r1', { goal, waypointId: 'P1' });
    expect(body).toEqual({
      request_id: 'r1',
      operation: 'add_intermediate',
      waypoint_id: 'P1',
      frame: 'map',
      x: 1,
      y: 2,
      z: 0,
      yaw: 0.5,
    });
    expect(() =>
      queueBody('set_final', 'r2', { goal: { ...goal, yawConfirmed: false }, waypointId: 'F1' }),
    ).toThrow();
    expect(() => queueBody('set_final', 'r3', { goal })).toThrow();
  });

  it('builds remove and clear requests', () => {
    expect(queueBody('remove', 'r4', { ids: ['P1'] })).toEqual({
      request_id: 'r4',
      operation: 'remove',
      ids: ['P1'],
    });
    expect(() => queueBody('remove', 'r5', { ids: [] })).toThrow();
    expect(queueBody('clear', 'r6')).toEqual({ request_id: 'r6', operation: 'clear' });
  });

  it('explains queue reasons and states', () => {
    expect(queueReason('intermediate_capacity')).toBe('中间点已达上限');
    expect(queueReason('something_new')).toBe('something_new');
    expect(queueStatusText(undefined)).toBe('尚未收到队列状态');
    expect(queueStatusText(state())).toBe('队列为空');
    expect(queueStatusText(state({ intermediates: [point('P1')] }))).toContain('设置终点后开始');
    expect(queueStatusText(state({ final: point('F1'), active_id: 'P1' }))).toBe('正在前往 P1');
    expect(queueStatusText(state({ final: point('F1'), completed: true }))).toContain('完成');
  });
});
