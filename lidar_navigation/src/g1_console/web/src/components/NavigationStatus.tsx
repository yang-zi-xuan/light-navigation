import type { Display } from '../api/types';
import { displayAge } from '../api/displayAge';

const modeLabels: Record<string, string> = {
  aligning: '原地对齐',
  braking: '转向前减速',
  tracking: '路径跟踪',
  terminal: '终点对齐',
  stopped: '已停止',
};

const reasonLabels: Record<string, string> = {
  rotate_to_path: '调整至路径方向',
  braking_for_alignment: '减速准备原地转向',
  regulated_tracking: '速度调节',
  tracking: '正常跟踪',
  terminal_alignment: '调整终点朝向',
  goal_reached: '已到达目标',
};

function metric(value: unknown, label: string, unit: string, digits: number): string | undefined {
  return typeof value === 'number' && Number.isFinite(value)
    ? `${label} ${value.toFixed(digits)} ${unit}`
    : undefined;
}

// Status freshness uses envelope arrival time; reading the cache never refreshes it.
function navigationParts(display: Display | undefined, now: number): string[] {
  if (!display) return ['等待数据'];
  const age = displayAge(display, now);
  if (display.error) return [display.error];
  if (age === undefined || age > 2) return ['数据已过期'];
  const data = display.message?.data;
  if (typeof data !== 'string') return ['状态格式无效'];
  try {
    const parsed: unknown = JSON.parse(data);
    if (typeof parsed !== 'object' || parsed === null || Array.isArray(parsed)) return [data];
    const status = parsed as Record<string, unknown>;
    const mode = status.mode;
    const reason = status.reason;
    const fields = [
      typeof mode === 'string' && mode.length ? (modeLabels[mode] ?? mode) : undefined,
      typeof reason === 'string' && reason.length ? (reasonLabels[reason] ?? reason) : undefined,
      metric(status.command_vx_m_s, '前向速度', 'm/s', 2),
      metric(status.command_yaw_rad_s, '角速度', 'rad/s', 2),
      metric(status.heading_error_rad, '航向误差', 'rad', 2),
      metric(status.speed_limit_m_s, '速度参考', 'm/s', 2),
      metric(status.curvature_m_inv, '曲率', 'm⁻¹', 2),
      metric(status.compute_ms, '计算耗时', 'ms', 2),
      metric(status.solve_ms, '求解', 'ms', 2),
    ].filter((field): field is string => typeof field === 'string');
    return fields.length ? fields : [data];
  } catch {
    return [data];
  }
}

export function navigationText(display: Display | undefined, now: number): string {
  return navigationParts(display, now).join(' · ');
}

function stamp(value: any): string {
  return value && Number.isInteger(value.sec) && Number.isInteger(value.nanosec)
    ? `${value.sec}.${String(value.nanosec).padStart(9, '0')}`
    : '未提供';
}

export default function NavigationStatus({
  displays,
  now,
}: {
  displays: Map<string, Display>;
  now: number;
}) {
  const result = displays.get('relative_goal_result');
  const message = result?.message;
  const age = displayAge(result, now);
  const trajectory = displays.get('trajectory');
  const trajectoryAge = displayAge(trajectory, now);
  const trajectoryStatus = !trajectory
    ? '等待优化轨迹'
    : trajectory.error ||
      (trajectoryAge === undefined
        ? '轨迹接收时间未知'
        : `最近轨迹 ${trajectoryAge.toFixed(1)} s 前接收`);
  const statusParts = navigationParts(displays.get('forward_controller_status'), now);
  return (
    <section className="panel-section" aria-label="导航状态">
      <div className="section-title">
        <h2>导航状态</h2>
      </div>
      <dl className="detail-list">
        <div>
          <dt>优化轨迹</dt>
          <dd>{trajectoryStatus}</dd>
        </div>
        <div>
          <dt>前向控制</dt>
          <dd>
            {statusParts.map((part, index) => (
              <span key={index} style={{ display: 'block' }}>
                {part}
              </span>
            ))}
          </dd>
        </div>
      </dl>
      {message && (
        <>
          <p className="hint">
            最近相对目标回执{age === undefined ? '' : `，${age.toFixed(1)} s 前`}
          </p>
          <dl className="detail-list">
            <div>
              <dt>请求</dt>
              <dd>{message.request_id}</dd>
            </div>
            <div>
              <dt>转换结果</dt>
              <dd>
                {message.accepted ? '已发布世界目标' : '已拒绝'}：{message.reason}
              </dd>
            </div>
            <div>
              <dt>参考时间</dt>
              <dd>{stamp(message.reference_stamp)}</dd>
            </div>
            <div>
              <dt>匹配时间</dt>
              <dd>{stamp(message.matched_odom_stamp)}</dd>
            </div>
          </dl>
        </>
      )}
      <p className="hint">回执表示目标转换或发布结果。导航到达状态由控制器单独报告。</p>
    </section>
  );
}
