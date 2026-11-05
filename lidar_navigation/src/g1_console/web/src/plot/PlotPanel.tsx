// 单个图表：标题栏、画布和序列统计表。

import { formatValue } from './plotStats';
import PlotCanvas from './PlotCanvas';
import { seriesLabel } from './seriesLabel';
import type { PanelDef } from './plotLayout';
import type { View } from './plotView';
import Icon from '../components/Icon';

type Props = {
  index: number;
  panel: PanelDef;
  view: View;
  windowSeconds: number;
  active: boolean;
  onActivate: () => void;
  onPatch: (patch: Partial<PanelDef>) => void;
  onRemoveSeries: (seriesId: string) => void;
  onToggleSeries: (seriesId: string) => void;
  onRemovePanel: () => void;
  canRemove: boolean;
};

// 图表区域：激活后字段列表中的点击会把序列加入该图表；统计量按当前时间窗口计算。
export default function PlotPanel(props: Props) {
  const { panel, view, active } = props;
  const locked = panel.yMin !== undefined && panel.yMax !== undefined;
  return (
    <section
      className={'plot-panel' + (active ? ' active' : '')}
      aria-label={'图表 ' + (props.index + 1)}
      onPointerDown={props.onActivate}
    >
      <header>
        <h2>图表 {props.index + 1}</h2>
        {active && <span className="plot-active-tag">字段将加入此图</span>}
        <div className="segmented" aria-label="图表类型">
          <button
            className={panel.mode === 'time' ? 'selected' : ''}
            onClick={() => props.onPatch({ mode: 'time' })}
          >
            时间曲线
          </button>
          <button
            className={panel.mode === 'xy' ? 'selected' : ''}
            onClick={() => props.onPatch({ mode: 'xy' })}
            title="第一条序列作 X，第二条序列作 Y"
          >
            XY 轨迹
          </button>
        </div>
        {panel.mode === 'time' && (
          <button
            className="button compact"
            disabled={view.empty && !locked}
            title={locked ? '恢复纵轴自动缩放' : '把当前纵轴范围固定下来'}
            onClick={() =>
              props.onPatch(
                locked
                  ? { yMin: undefined, yMax: undefined }
                  : { yMin: view.range.y0, yMax: view.range.y1 },
              )
            }
          >
            {locked ? '纵轴自动' : '锁定纵轴'}
          </button>
        )}
        <button
          className="icon-button"
          aria-label="删除此图表"
          title={props.canRemove ? '删除此图表' : '清空此图表'}
          onClick={props.onRemovePanel}
        >
          <Icon name="trash" size={16} />
        </button>
      </header>
      <PlotCanvas view={view} panel={panel} windowSeconds={props.windowSeconds} />
      {panel.series.length > 0 && (
        <table className="series-table">
          <thead>
            <tr>
              <th scope="col">序列</th>
              <th scope="col">当前</th>
              <th scope="col">最小</th>
              <th scope="col">最大</th>
              <th scope="col">平均</th>
              <th scope="col">
                <span className="visually-hidden">操作</span>
              </th>
            </tr>
          </thead>
          <tbody>
            {view.lines.map((line, i) => (
              <tr key={line.series.id} className={line.series.hidden ? 'dim' : ''}>
                <th scope="row">
                  <div className="series-name">
                    <button
                      className="swatch-button"
                      aria-pressed={!line.series.hidden}
                      aria-label={
                        (line.series.hidden ? '显示 ' : '隐藏 ') + seriesLabel(line.series)
                      }
                      onClick={() => props.onToggleSeries(line.series.id)}
                    >
                      <i style={{ background: line.series.color }} />
                    </button>
                    <span title={line.series.topic + '  ' + line.series.path}>
                      {panel.mode === 'xy' && i < 2 && (
                        <b className="axis-tag">{i === 0 ? 'X' : 'Y'}</b>
                      )}
                      {seriesLabel(line.series)}
                    </span>
                  </div>
                </th>
                <td>{formatValue(line.stats.last)}</td>
                <td>{formatValue(line.stats.min)}</td>
                <td>{formatValue(line.stats.max)}</td>
                <td>{formatValue(line.stats.mean)}</td>
                <td>
                  <button
                    className="icon-button"
                    aria-label={'移除 ' + seriesLabel(line.series)}
                    onClick={() => props.onRemoveSeries(line.series.id)}
                  >
                    <Icon name="close" size={14} />
                  </button>
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
    </section>
  );
}
