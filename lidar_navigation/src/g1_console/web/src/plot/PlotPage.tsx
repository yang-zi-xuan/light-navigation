// 曲线页：话题字段列表、多图表布局、窗口与暂停控制、CSV 导出。

import { useMemo, useState, useSyncExternalStore } from 'react';
import FieldPicker from './FieldPicker';
import PlotPanel from './PlotPanel';
import { buildView, toCsv } from './plotView';
import { MAX_PANELS, WINDOWS, desiredTopics } from './plotLayout';
import type { PlotStore } from './plotStore';
import type { usePlots } from './usePlots';
import Icon from '../components/Icon';

type Props = {
  store: PlotStore;
  connected: boolean;
  plots: ReturnType<typeof usePlots>;
};

// 订阅样本库的变更版本号；样本库内部已按动画帧合并通知。
function useStoreVersion(store: PlotStore) {
  return useSyncExternalStore(
    (listener) => store.subscribe(listener),
    () => store.version,
  );
}

// 把窗口秒数写成按钮文字。
const windowLabel = (seconds: number) => (seconds >= 60 ? seconds / 60 + ' 分钟' : seconds + ' 秒');

// 下载文本文件：创建临时 Blob 地址，点击后立即释放。
function download(name: string, text: string) {
  const url = URL.createObjectURL(new Blob([text], { type: 'text/csv;charset=utf-8' }));
  const link = document.createElement('a');
  link.href = url;
  link.download = name;
  link.click();
  URL.revokeObjectURL(url);
}

export default function PlotPage({ store, connected, plots }: Props) {
  const version = useStoreVersion(store);
  const { layout, actions, paused, setPaused, errors, info } = plots;
  const [frozen, setFrozen] = useState<number | undefined>();
  const topics = desiredTopics(layout);
  const used = [...new Set(layout.panels.flatMap((panel) => panel.series.map((s) => s.topic)))];
  const source = useMemo(
    () => ({
      samples: (t: string) => store.samples.get(t),
      latest: (t: string) => store.latest(t),
    }),
    [store],
  );
  // 各图表的绘制数据；样本版本、窗口或暂停点变化时重新整理。
  const views = useMemo(
    () =>
      layout.panels.map((panel) =>
        buildView(source, panel, layout.windowSeconds, paused ? frozen : undefined),
      ),
    [layout.panels, layout.windowSeconds, paused, frozen, source, version],
  );

  // 暂停时把窗口右端固定在当前最新样本，继续时恢复跟随。
  const togglePause = () => {
    if (!paused) {
      const ends = used
        .map((topic) => store.latest(topic))
        .filter((t): t is number => t !== undefined);
      setFrozen(ends.length ? Math.max(...ends) : undefined);
    }
    setPaused(!paused);
  };

  const exportCsv = () => {
    const stamp = new Date().toISOString().replace(/[-:]/g, '').slice(0, 15);
    download(
      `g1_plot_${stamp}.csv`,
      toCsv(layout.panels.map((panel, i) => ({ panel, view: views[i] }))),
    );
  };
  const hasSeries = layout.panels.some((panel) => panel.series.length);

  return (
    <div className="plot-page">
      <FieldPicker
        store={store}
        version={version}
        connected={connected}
        topics={topics}
        watching={layout.watching}
        usedTopics={used}
        info={info}
        errors={errors}
        onAdd={actions.add}
        onWatch={actions.watch}
        onUnwatch={actions.unwatch}
      />
      <div className="plot-main">
        <div className="plot-toolbar">
          <div className="segmented" aria-label="时间窗口">
            {WINDOWS.map((seconds) => (
              <button
                key={seconds}
                className={layout.windowSeconds === seconds ? 'selected' : ''}
                onClick={() => actions.setWindow(seconds)}
              >
                {windowLabel(seconds)}
              </button>
            ))}
          </div>
          <button
            className={'button compact' + (paused ? ' primary' : '')}
            onClick={togglePause}
            title="暂停时停止订阅，保留当前曲线；继续后接收新样本"
          >
            <Icon name={paused ? 'play' : 'pause'} size={15} />
            {paused ? '继续' : '暂停'}
          </button>
          <button
            className="button compact"
            onClick={actions.addPanel}
            disabled={layout.panels.length >= MAX_PANELS}
          >
            <Icon name="plus" size={15} />
            添加图表
          </button>
          <span className="plot-spacer" />
          <button className="button compact" onClick={() => store.clear()} disabled={!hasSeries}>
            清空数据
          </button>
          <button className="button compact" onClick={exportCsv} disabled={!hasSeries}>
            <Icon name="download" size={15} />
            导出 CSV
          </button>
        </div>
        {!connected && (
          <p className="notice error">连接已断开，曲线暂停更新，重连后自动恢复订阅。</p>
        )}
        <div className={'plot-grid panels-' + layout.panels.length}>
          {layout.panels.map((panel, index) => (
            <PlotPanel
              key={panel.id}
              index={index}
              panel={panel}
              view={views[index]}
              windowSeconds={layout.windowSeconds}
              active={layout.active === panel.id}
              onActivate={() => actions.activate(panel.id)}
              onPatch={(patch) => actions.patch(panel.id, patch)}
              onRemoveSeries={(id) => actions.remove(panel.id, id)}
              onToggleSeries={(id) => actions.toggle(panel.id, id)}
              onRemovePanel={() => actions.removePanel(panel.id)}
              canRemove={layout.panels.length > 1}
            />
          ))}
        </div>
      </div>
    </div>
  );
}
