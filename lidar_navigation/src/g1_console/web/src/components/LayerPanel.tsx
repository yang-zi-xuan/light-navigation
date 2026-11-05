// 图层面板：按类别分组，显示每层状态、频率与年龄，并提供就地样式调节。

import { useState } from 'react';
import { ageText, displayAge } from '../api/displayAge';
import { displayFor } from '../api/displayFor';
import type { Config, Display, Layer } from '../api/types';
import { GROUPS, groupOf, shortType } from '../scene/layerKinds';
import { resolveStyle, type ColorBy, type LayerStyle, type StyleMap } from '../scene/style';
import type { LayerInfo } from '../scene/SceneView';
import Icon from './Icon';

type Props = {
  config?: Config;
  displays: Map<string, Display>;
  visible: Set<string>;
  errors: Record<string, string>;
  info: Record<string, LayerInfo>;
  styles: StyleMap;
  now: number;
  onToggle: (id: string) => void;
  onSetAll: (show: boolean) => void;
  onReset: () => void;
  onStyle: (id: string, patch: Partial<LayerStyle> | undefined) => void;
};

type Status = { key: 'live' | 'stale' | 'wait' | 'error' | 'off'; label: string };

// 由接收年龄、过期阈值和转换错误得到一个状态词，使同一层只给出一种明确状态。
function statusOf(
  layer: Layer,
  display: Display | undefined,
  error: string | undefined,
  now: number,
  shown: boolean,
): Status {
  if (!shown) return { key: 'off', label: '已隐藏' };
  if (error || display?.error) return { key: 'error', label: '错误' };
  if (!display) return { key: 'wait', label: '等待数据' };
  const age = displayAge(display, now);
  if (age !== undefined && layer.stale_seconds !== undefined && age > layer.stale_seconds)
    return { key: 'stale', label: '数据过期' };
  return { key: 'live', label: '正常' };
}

const COLOR_MODES: [ColorBy, string][] = [
  ['auto', '自动'],
  ['height', '高度'],
  ['intensity', '强度'],
  ['rgb', 'RGB'],
  ['distance', '距离'],
  ['flat', '单色'],
];

// 返回某类图层可调的样式项；没有可调项的类型不显示设置按钮。
function controlsFor(type: string) {
  switch (shortType(type)) {
    case 'PointCloud2':
      return ['colorBy', 'color', 'size', 'size_mode', 'history', 'alpha'];
    case 'LaserScan':
      return ['colorBy', 'color', 'size', 'alpha'];
    case 'OccupancyGrid':
    case 'SdfMap':
      return ['alpha'];
    case 'Odometry':
      return ['color', 'trail'];
    case 'Path':
    case 'PolygonStamped':
      return ['color', 'alpha'];
    case 'PoseArray':
    case 'PointStamped':
    case 'Range':
    case 'PoseWithCovarianceStamped':
      return ['color'];
    case 'TFMessage':
      return ['labels'];
    default:
      return [];
  }
}

// 单个图层的样式控件；改动立即写回样式表，恢复默认时清除该层覆盖。
function StyleControls({
  layer,
  style,
  onChange,
  onReset,
}: {
  layer: Layer;
  style: LayerStyle;
  onChange: (patch: Partial<LayerStyle>) => void;
  onReset: () => void;
}) {
  const items = controlsFor(layer.type);
  const showColor =
    items.includes('color') && (!items.includes('colorBy') || style.colorBy === 'flat');
  return (
    <div className="layer-style" role="group" aria-label={layer.label + ' 样式'}>
      {items.includes('colorBy') && (
        <label>
          <span>着色</span>
          <select
            value={style.colorBy}
            onChange={(e) => onChange({ colorBy: e.target.value as ColorBy })}
          >
            {COLOR_MODES.filter(
              ([id]) => !layer.type.endsWith('LaserScan') || !['auto', 'rgb'].includes(id),
            ).map(([id, text]) => (
              <option key={id} value={id}>
                {text}
              </option>
            ))}
          </select>
        </label>
      )}
      {items.includes('colorBy') &&
        style.color_transformer === 'rviz' &&
        ['height', 'intensity', 'distance'].includes(style.colorBy) && (
          <label className="inline">
            <input
              type="checkbox"
              checked={style.auto_bounds}
              onChange={(e) => onChange({ auto_bounds: e.target.checked })}
            />
            <span>自动取值范围</span>
          </label>
        )}
      {items.includes('colorBy') &&
        style.colorBy === 'height' &&
        !(style.color_transformer === 'rviz' && style.auto_bounds) && (
          <>
            <label>
              <span>高度色标下限</span>
              <input
                type="number"
                step="0.1"
                value={style.height_min_m}
                onChange={(e) => onChange({ height_min_m: Number(e.target.value) })}
              />
              <output>m</output>
            </label>
            <label>
              <span>高度色标上限</span>
              <input
                type="number"
                step="0.1"
                value={style.height_max_m}
                onChange={(e) => onChange({ height_max_m: Number(e.target.value) })}
              />
              <output>m</output>
            </label>
          </>
        )}
      {items.includes('colorBy') && style.colorBy === 'intensity' && !style.auto_bounds && (
        <>
          <label>
            <span>强度下限</span>
            <input
              type="number"
              value={style.intensity_min}
              onChange={(e) => onChange({ intensity_min: Number(e.target.value) })}
            />
          </label>
          <label>
            <span>强度上限</span>
            <input
              type="number"
              value={style.intensity_max}
              onChange={(e) => onChange({ intensity_max: Number(e.target.value) })}
            />
          </label>
        </>
      )}
      {showColor && (
        <label>
          <span>颜色</span>
          <input
            type="color"
            value={style.color}
            onChange={(e) => onChange({ color: e.target.value })}
          />
        </label>
      )}
      {items.includes('size') && (
        <>
          {items.includes('size_mode') && (
            <label>
              <span>点大小单位</span>
              <select
                value={style.size_mode}
                onChange={(e) => onChange({ size_mode: e.target.value as LayerStyle['size_mode'] })}
              >
                <option value="pixels">像素</option>
                <option value="meters">米</option>
              </select>
            </label>
          )}
          <label>
            <span>点大小</span>
            <input
              type="range"
              min={style.size_mode === 'pixels' ? 1 : 0.01}
              max={style.size_mode === 'pixels' ? 12 : 0.3}
              step={style.size_mode === 'pixels' ? 0.5 : 0.005}
              value={style.size_mode === 'pixels' ? style.size_pixels : style.size}
              onChange={(e) =>
                onChange(
                  style.size_mode === 'pixels'
                    ? { size_pixels: Number(e.target.value) }
                    : { size: Number(e.target.value) },
                )
              }
            />
            <output>
              {style.size_mode === 'pixels'
                ? style.size_pixels + ' px'
                : (style.size * 100).toFixed(1) + ' cm'}
            </output>
          </label>
        </>
      )}
      {items.includes('history') && (
        <>
          <label>
            <span>保留时长</span>
            <input
              type="number"
              min="0"
              max="10"
              step="0.1"
              value={style.decay_seconds}
              onChange={(e) => onChange({ decay_seconds: Number(e.target.value) })}
            />
            <output>{style.decay_seconds ? 's' : '仅最新帧'}</output>
          </label>
          <label>
            <span>历史点数上限</span>
            <input
              type="number"
              min="1000"
              max="2000000"
              step="1000"
              value={style.max_history_points}
              onChange={(e) => onChange({ max_history_points: Number(e.target.value) })}
            />
          </label>
          <label>
            <span>历史帧数上限</span>
            <input
              type="number"
              min="1"
              max="2048"
              step="1"
              value={style.max_history_frames}
              onChange={(e) => onChange({ max_history_frames: Number(e.target.value) })}
            />
          </label>
        </>
      )}
      {items.includes('alpha') && (
        <label>
          <span>不透明度</span>
          <input
            type="range"
            min="0.1"
            max="1"
            step="0.05"
            value={style.alpha}
            onChange={(e) => onChange({ alpha: Number(e.target.value) })}
          />
          <output>{Math.round(style.alpha * 100)}%</output>
        </label>
      )}
      {items.includes('trail') && (
        <label>
          <span>尾迹点数</span>
          <input
            type="range"
            min="0"
            max="1000"
            step="50"
            value={style.trail}
            onChange={(e) => onChange({ trail: Number(e.target.value) })}
          />
          <output>{style.trail ? style.trail : '关闭'}</output>
        </label>
      )}
      {items.includes('labels') && (
        <label className="inline">
          <input
            type="checkbox"
            checked={style.labels}
            onChange={(e) => onChange({ labels: e.target.checked })}
          />
          <span>显示坐标系名称</span>
        </label>
      )}
      <button className="link-button" onClick={onReset}>
        恢复默认
      </button>
    </div>
  );
}

// 展示分组后的全部图层；已隐藏的大数据图层只订阅统计，不渲染。
export default function LayerPanel({
  config,
  displays,
  visible,
  errors,
  info,
  styles,
  now,
  onToggle,
  onSetAll,
  onReset,
  onStyle,
}: Props) {
  const [open, setOpen] = useState('');
  const layers = config?.layers ?? [];
  return (
    <div className="panel-section layer-panel">
      <div className="section-title">
        <h2>显示图层</h2>
        <span className="small-note">
          {layers.filter((layer) => visible.has(layer.id)).length} / {layers.length} 个显示
        </span>
      </div>
      <div className="layer-bulk">
        <button className="link-button" onClick={() => onSetAll(true)}>
          全部显示
        </button>
        <button className="link-button" onClick={() => onSetAll(false)}>
          全部隐藏
        </button>
        <button className="link-button" onClick={onReset}>
          恢复默认图层
        </button>
      </div>
      {config?.description && <p className="hint">{config.description}</p>}
      {GROUPS.map((group) => {
        const members = layers.filter((layer) => groupOf(layer.type) === group.id);
        if (!members.length) return null;
        return (
          <section className="layer-group" key={group.id} aria-label={group.label}>
            <h3>
              {group.label}
              <small>{members.length}</small>
            </h3>
            {members.map((layer) => {
              const display = displayFor(displays, layer);
              const shown = visible.has(layer.id);
              const status = statusOf(layer, display, errors[layer.id], now, shown);
              const age = displayAge(display, now);
              const detail = info[layer.id];
              const resolved = resolveStyle(layer.type, { ...layer.style, ...styles[layer.id] });
              const adjustable = controlsFor(layer.type).length > 0;
              return (
                <div className={'layer-row ' + status.key} key={layer.id}>
                  <label className="layer-main">
                    <input type="checkbox" checked={shown} onChange={() => onToggle(layer.id)} />
                    <span className="layer-text">
                      <strong>{layer.label}</strong>
                      <small className="layer-topic">{layer.topic}</small>
                    </span>
                    <span className={'status-chip ' + status.key}>{status.label}</span>
                  </label>
                  <div className="layer-meta">
                    {errors[layer.id] || display?.error ? (
                      <span className="error-text">{errors[layer.id] || display?.error}</span>
                    ) : display ? (
                      <>
                        <span>
                          ROS{' '}
                          {(age !== undefined && age > 2 ? 0 : (display.rate_hz ?? 0)).toFixed(1)}{' '}
                          Hz
                        </span>
                        {display.conversion_rate_hz !== undefined && (
                          <span>
                            转换{' '}
                            {(age !== undefined && age > 2
                              ? 0
                              : display.conversion_rate_hz
                            ).toFixed(1)}{' '}
                            Hz
                          </span>
                        )}
                        {display.browser_receive_hz !== undefined && (
                          <span>
                            浏览器收帧{' '}
                            {(now - (display.localTime ?? now) >= 1000
                              ? 0
                              : display.browser_receive_hz
                            ).toFixed(1)}{' '}
                            Hz
                          </span>
                        )}
                        {detail?.scene_rate_hz !== undefined && (
                          <span>场景提交 {detail.scene_rate_hz.toFixed(1)} Hz</span>
                        )}
                        <span>{ageText(age)}</span>
                        {display.type.endsWith('/PointCloud2') && age !== undefined && (
                          <span>
                            链路 {Math.round(age * 1000)} ms · 排队{' '}
                            {Math.round((display.queue_seconds ?? 0) * 1000)} ms
                          </span>
                        )}
                        {detail && detail.count > 0 && (
                          <span>{detail.count.toLocaleString()} 项</span>
                        )}
                        {detail?.history_frames !== undefined && (
                          <span>
                            保留 {detail.history_frames} 帧 ·{' '}
                            {detail.history_span_seconds?.toFixed(2) ?? '0.00'} s
                          </span>
                        )}
                        {display.type.endsWith('/PointCloud2') && (
                          <span
                            className={
                              display.pending_dropped_frames ||
                              display.stream_dropped_frames ||
                              display.browser_dropped_frames
                                ? 'error-text'
                                : ''
                            }
                          >
                            丢帧 转换 {display.pending_dropped_frames ?? 0} / 发送{' '}
                            {display.stream_dropped_frames ?? 0} / 浏览器{' '}
                            {display.browser_dropped_frames ?? 0}
                          </span>
                        )}
                        {display.stream_source_points !== undefined && (
                          <span>
                            本帧传输{' '}
                            {display.stream_source_points - (display.stream_sampled_points ?? 0)}/
                            {display.stream_source_points} 点 · 帧内抽样{' '}
                            {display.stream_sampled_points ?? 0} 点
                          </span>
                        )}
                      </>
                    ) : (
                      <span>{shown ? '尚未收到该话题的消息' : ''}</span>
                    )}
                    {adjustable && (
                      <button
                        className="icon-button layer-style-toggle"
                        aria-label={layer.label + ' 样式设置'}
                        aria-expanded={open === layer.id}
                        title="样式设置"
                        onClick={() => setOpen(open === layer.id ? '' : layer.id)}
                      >
                        <Icon name="settings" size={14} />
                        样式
                      </button>
                    )}
                  </div>
                  {detail?.warnings.map((warning) => (
                    <p className="layer-warning" key={warning}>
                      {warning}
                    </p>
                  ))}
                  {open === layer.id && adjustable && (
                    <StyleControls
                      layer={layer}
                      style={resolved}
                      onChange={(patch) => onStyle(layer.id, { ...styles[layer.id], ...patch })}
                      onReset={() => onStyle(layer.id, undefined)}
                    />
                  )}
                </div>
              );
            })}
          </section>
        );
      })}
      <p className="hint">隐藏图层只改变显示，不影响导航。</p>
      {config?.advanced_url && (
        <a
          className="button full"
          href={config.advanced_url}
          target="_blank"
          rel="noopener noreferrer"
        >
          打开高级工作台
          <Icon name="external" size={15} />
        </a>
      )}
    </div>
  );
}
