import { describe, expect, it } from 'vitest';
import NavigationStatus, { navigationText } from './NavigationStatus';
import { renderToStaticMarkup } from 'react-dom/server';
import { goalFromDrag } from '../scene/decode';
import type { Display } from '../api/types';

describe('navigation display contracts', () => {
  const display = (data: string): Display => ({
    kind: 'display',
    topic: '/g1/controller/status',
    type: 'std_msgs/msg/String',
    frame: '',
    received_at: 1,
    localTime: 1000,
    message: { data },
    age_seconds: 0,
  });
  it('shows controller mode and stop reason without refreshing cached status', () => {
    const value = display(JSON.stringify({ mode: 'stopped', reason: 'stale_odometry' }));
    expect(navigationText(value, 1100)).toBe('已停止 · stale_odometry');
    expect(navigationText(value, 4000)).toBe('数据已过期');
    expect(navigationText(undefined, 1100)).toBe('等待数据');
    expect(navigationText(display('stale_odometry'), 1100)).toBe('stale_odometry');
  });
  it('shows alignment, braking, and regulated turning with command metrics', () => {
    const metrics = {
      command_vx_m_s: 0.24,
      command_yaw_rad_s: -0.31,
      heading_error_rad: -0.82,
      speed_limit_m_s: 0.36,
      curvature_m_inv: -0.75,
      compute_ms: 0.037,
    };
    expect(
      navigationText(
        display(JSON.stringify({ mode: 'aligning', reason: 'rotate_to_path', ...metrics })),
        1100,
      ),
    ).toContain('原地对齐 · 调整至路径方向');
    expect(
      navigationText(
        display(JSON.stringify({ mode: 'braking', reason: 'braking_for_alignment', ...metrics })),
        1100,
      ),
    ).toContain('转向前减速 · 减速准备原地转向');
    const turning = navigationText(
      display(JSON.stringify({ mode: 'tracking', reason: 'regulated_tracking', ...metrics })),
      1100,
    );
    expect(turning).toContain('路径跟踪 · 速度调节');
    expect(turning).toContain('前向速度 0.24 m/s');
    expect(turning).toContain('角速度 -0.31 rad/s');
    expect(turning).toContain('航向误差 -0.82 rad');
    expect(turning).toContain('速度参考 0.36 m/s');
    expect(turning).toContain('曲率 -0.75 m⁻¹');
    expect(turning).toContain('计算耗时 0.04 ms');
    expect(
      navigationText(display(JSON.stringify({ mode: 'terminal', reason: 'goal_reached' })), 1100),
    ).toBe('终点对齐 · 已到达目标');
  });
  it('retains legacy status fields and ignores invalid metrics', () => {
    expect(
      navigationText(
        display(JSON.stringify({ mode: 'legacy', reason: 'custom_reason', solve_ms: 1.25 })),
        1100,
      ),
    ).toBe('legacy · custom_reason · 求解 1.25 ms');
    expect(
      navigationText(
        display(JSON.stringify({ mode: 'tracking', command_vx_m_s: '0.8', compute_ms: null })),
        1100,
      ),
    ).toBe('路径跟踪');
  });
  it('requires explicit heading for a click and preserves a drag heading', () => {
    const origin = { x: 1, y: 2, z: 0 };
    expect(goalFromDrag(origin, origin, 'map').yawConfirmed).toBe(false);
    const drag = goalFromDrag(origin, { x: 1, y: 3, z: 0 }, 'map');
    expect(drag.yawConfirmed).toBe(true);
    expect(drag.yaw).toBeCloseTo(Math.PI / 2);
  });
  it('reports the last optimizer trajectory arrival without inventing planner state', () => {
    const value = {
      ...display(''),
      message: { markers: [] },
    };
    const html = renderToStaticMarkup(
      <NavigationStatus displays={new Map([['trajectory', value]])} now={1200} />,
    );
    expect(html).toContain('最近轨迹 0.2 s 前接收');
    expect(html).not.toContain('路径规划状态');
  });
});
