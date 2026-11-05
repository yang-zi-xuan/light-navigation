// 真实 ROS 数据工作台：独立切换原始雷达、处理点云和二维地图，曲线与数据页共用只读连接。

import { useCallback, useEffect, useMemo, useState } from 'react';
import { useConsole } from './api/useConsole';
import type { Goal } from './api/types';
import { selectView } from './api/viewConfiguration';
import { displayDemand, usePageVisible } from './api/displayDemand';
import { displayFor } from './api/displayFor';
import {
  loadVisibility,
  preferenceScope,
  saveVisibility,
  visibleLayerIds,
} from './api/viewPreferences';
import Icon from './components/Icon';
import DataPage from './components/DataPage';
import ImageDock from './components/ImageDock';
import LayerPanel from './components/LayerPanel';
import SceneView, { type Report, type Tool, type View } from './scene/SceneView';
import GoalPanel from './components/GoalPanel';
import QueuePanel from './components/QueuePanel';
import NavigationStatus from './components/NavigationStatus';
import SettingsPage from './components/SettingsPage';
import PlotPage from './plot/PlotPage';
import { usePlots } from './plot/usePlots';
import { isImage } from './scene/layerKinds';
import { rampCss } from './scene/colormap';
import { loadStyles, saveStyles, type LayerStyle, type StyleMap } from './scene/style';

// 页面操作仅改变显示和只读订阅；目标发布入口由服务端配置显式启用。
export default function App() {
  const [source, setSource] = useState('map');
  const [page, setPage] = useState('view');
  const pageVisible = usePageVisible();
  const data = useConsole();
  const plots = usePlots(
    data.connected,
    data.plotStore,
    page === 'plot' && pageVisible,
    data.sessionId,
  );
  const [now, setNow] = useState(performance.now());
  useEffect(() => {
    const timer = setInterval(() => setNow(performance.now()), 1000);
    return () => clearInterval(timer);
  }, []);
  const [tab, setTab] = useState('layers');
  const [view, setView] = useState<View>('2d');
  const [tool, setTool] = useState<Tool>('view');
  const [fitKey, setFitKey] = useState(0);
  const [visible, setVisible] = useState<Set<string>>(new Set());
  const [goal, setGoal] = useState<Goal>();
  const [styles, setStyles] = useState<StyleMap>({});
  const [notice, setNotice] = useState('');
  const [report, setReport] = useState<Report>({ errors: {}, info: {} });
  const config = useMemo(
    () => (data.config ? selectView(data.config, source) : undefined),
    [data.config, source],
  );
  const scope = config ? preferenceScope(config) : '';

  useEffect(() => {
    data.setLayers(displayDemand(config, visible, page === 'view' && pageVisible));
  }, [data.connected, data.setLayers, config, visible, page, pageVisible]);

  useEffect(() => {
    if (!config) return;
    setVisible(loadVisibility(config));
    setStyles(loadStyles(preferenceScope(config)));
    setTab('layers');
    setGoal(undefined);
    setTool('view');
    setReport({ errors: {}, info: {} });
  }, [config]);

  const showNotice = useCallback((text: string) => setNotice(text), []);
  const chooseGoal = (value: Goal) => {
    setGoal(value);
    setTool('view');
    setTab('goal');
  };
  const commitVisible = (next: Set<string>) => {
    setVisible(next);
    if (config) saveVisibility(config, next);
  };
  const resetLayers = () => {
    if (!config) return;
    commitVisible(new Set(visibleLayerIds(config)));
    setStyles({});
    saveStyles(scope, {});
    setFitKey((old) => old + 1);
  };
  const toggleLayer = (id: string) => {
    const next = new Set(visible);
    next.has(id) ? next.delete(id) : next.add(id);
    commitVisible(next);
  };
  const changeStyle = (id: string, patch: Partial<LayerStyle> | undefined) =>
    setStyles((old) => {
      const next = { ...old };
      if (patch) next[id] = patch;
      else delete next[id];
      saveStyles(scope, next);
      return next;
    });
  const nav = [
    { id: 'view', label: '工作台', icon: 'view' },
    { id: 'plot', label: '曲线', icon: 'chart' },
    { id: 'data', label: '数据', icon: 'data' },
    { id: 'settings', label: '设置', icon: 'settings' },
  ];
  const layers = config?.layers || [];
  const imageLayers = layers.filter((layer) => isImage(layer.type));
  const received = layers.filter((layer) => displayFor(data.displays, layer)).length;
  const errorCount = Object.keys(report.errors).length;
  const legendLayer = layers.find(
    (layer) => visible.has(layer.id) && report.info[layer.id]?.legend,
  );
  const legend = legendLayer ? report.info[legendLayer.id].legend! : undefined;
  const goalsEnabled = config?.goals.enabled === true && config.goals.frame === config.fixed_frame;

  return (
    <div className="app-shell">
      <aside className="sidebar">
        <a className="brand" href="#" aria-label="G1 工作台" onClick={() => setPage('view')}>
          <span className="brand-mark">G</span>
          <span>G1</span>
        </a>
        <nav aria-label="主导航">
          {nav.map((item) => (
            <button
              key={item.id}
              className={'nav-button ' + (page === item.id ? 'active' : '')}
              aria-current={page === item.id ? 'page' : undefined}
              onClick={() => setPage(item.id)}
            >
              <Icon name={item.icon} />
              <span>{item.label}</span>
            </button>
          ))}
        </nav>
        <div className="sidebar-bottom">
          <span className="robot-dot" />
          <div>
            Unitree G1<small>实时 ROS 数据</small>
          </div>
        </div>
      </aside>
      <main className="main-shell">
        <header className="topbar">
          <div className="breadcrumb">
            <span>G1</span>
            <span>/</span>
            <strong>{nav.find((item) => item.id === page)?.label}</strong>
          </div>
          <div className="top-status">
            <span className="mode-pill">{config?.title || '真实数据工作台'}</span>
            <span className={'connection ' + (data.connected ? 'online' : '')}>
              <i />
              {data.connected ? '网页已连接' : '网页未连接'}
            </span>
          </div>
        </header>
        {(notice || data.error) && (
          <div className="alert" role="alert">
            <span>{notice || data.error}</span>
            <button
              onClick={() => {
                setNotice('');
                if (data.error) data.reconnect();
              }}
            >
              {notice ? '关闭' : '重新连接'}
            </button>
          </div>
        )}
        {page === 'view' && (
          <div className="workbench">
            {!!data.config?.views?.length && (
              <div className="source-tabs" role="tablist" aria-label="数据视图">
                {data.config.views.map((item) => (
                  <button
                    key={item.id}
                    role="tab"
                    aria-selected={source === item.id}
                    className={source === item.id ? 'selected' : ''}
                    onClick={() => {
                      setSource(item.id);
                      setView(item.id === 'map' ? '2d' : '3d');
                    }}
                  >
                    <strong>{item.title}</strong>
                  </button>
                ))}
              </div>
            )}
            <section className="viewer-section">
              <div className="viewer-toolbar">
                <div className="segmented" role="group" aria-label="视角">
                  {(
                    [
                      ['3d', '3D 视图'],
                      ['2d', '俯视图'],
                      ['follow', '跟随'],
                    ] as const
                  ).map(([id, label]) => (
                    <button
                      key={id}
                      className={view === id ? 'selected' : ''}
                      aria-pressed={view === id}
                      title={
                        id === 'follow'
                          ? '相机跟随雷达参考位姿'
                          : id === '2d'
                            ? '正交俯视，适合读地图'
                            : '透视三维视角'
                      }
                      onClick={() => setView(id)}
                    >
                      {label}
                    </button>
                  ))}
                </div>
                <span className="frame-label">
                  坐标系 <b>{config?.fixed_frame || '等待配置'}</b>
                </span>
                <div className="viewer-tools">
                  {goalsEnabled && (
                    <button
                      className={'button compact ' + (tool === 'goal' ? 'primary' : '')}
                      aria-pressed={tool === 'goal'}
                      onClick={() => {
                        setTool(tool === 'goal' ? 'view' : 'goal');
                        setTab('goal');
                      }}
                    >
                      <Icon name="target" size={16} />
                      {tool === 'goal' ? '取消选点' : '设置目标'}
                    </button>
                  )}
                  <button
                    className={'button compact ' + (tool === 'measure' ? 'primary' : '')}
                    aria-pressed={tool === 'measure'}
                    title="在当前坐标系 z=0 参考平面上测量两点距离"
                    onClick={() => setTool(tool === 'measure' ? 'view' : 'measure')}
                    disabled={!config}
                  >
                    <Icon name="ruler" size={16} />
                    测距
                  </button>
                  <button
                    className="icon-button"
                    title="适配视图到当前数据"
                    aria-label="适配视图"
                    onClick={() => setFitKey((old) => old + 1)}
                  >
                    <Icon name="fit" size={18} />
                  </button>
                </div>
              </div>
              <div className={'scene-wrapper' + (source === 'map' ? ' scene-light' : '')}>
                {config && (
                  <SceneView
                    key={scope}
                    layers={layers}
                    displays={data.displays}
                    visible={visible}
                    styles={styles}
                    view={view}
                    tool={tool}
                    goal={goal}
                    queue={
                      goalsEnabled && config.goals.queue?.enabled ? data.queue?.state : undefined
                    }
                    frame={config.fixed_frame}
                    appearance={config.scene}
                    fitKey={fitKey}
                    onGoal={chooseGoal}
                    onReport={setReport}
                  />
                )}
                <div className="scene-caption">
                  <span className="scene-caption-title">{config?.title || '实时空间视图'}</span>
                  <span>
                    {tool === 'goal'
                      ? '点击参考平面选位置，拖动设置朝向'
                      : tool === 'measure'
                        ? '依次点击参考平面两点，得到距离'
                        : view === '2d'
                          ? '拖动平移 / 滚轮缩放'
                          : '拖动旋转 / 滚轮缩放 / 右键平移'}
                  </span>
                </div>
                {legend && legendLayer && (
                  <div className="hud legend" aria-label={legend.title + ' 色带'}>
                    <span className="legend-title">
                      {legendLayer.label} · {legend.title}
                    </span>
                    <i style={{ background: legend.css || rampCss() }} />
                    <span className="legend-range">
                      <b>{legend.min.toFixed(2)}</b>
                      <b>
                        {legend.max.toFixed(2)}
                        {legend.unit && ' ' + legend.unit}
                      </b>
                    </span>
                  </div>
                )}
                {config && (!visible.size || !received) && (
                  <div className="scene-empty">
                    <Icon name="layers" size={34} />
                    <strong>{visible.size ? '等待真实空间数据' : '当前图层全部隐藏'}</strong>
                    <p>
                      {visible.size
                        ? '尚未收到当前视图的数据，请确认生产节点与控制台使用同一 ROS domain。'
                        : '恢复默认图层后显示已接收的数据。'}
                    </p>
                    {visible.size ? (
                      <>
                        <p className="empty-topics">
                          {layers
                            .filter((layer) => visible.has(layer.id))
                            .map((layer) => layer.topic)
                            .join(' · ')}
                        </p>
                        <button className="button" onClick={() => setPage('data')}>
                          查看话题与发布端
                        </button>
                      </>
                    ) : (
                      <button className="button" onClick={resetLayers}>
                        恢复默认图层
                      </button>
                    )}
                  </div>
                )}
                <ImageDock
                  layers={imageLayers}
                  displays={data.displays}
                  visible={visible}
                  now={now}
                />
                <div className="axis-legend">
                  <span className="axis-x">x</span>
                  <span className="axis-y">y</span>
                  <span className="axis-z">z</span>
                  <span>单位 m</span>
                </div>
              </div>
              <div className="viewer-status">
                <span>
                  <i className={data.connected && received ? 'live-dot' : 'offline-dot'} />
                  {received} / {layers.length} 个图层已接收
                </span>
                <span>
                  {errorCount ? errorCount + ' 个显示异常，详见图层面板' : '只读显示 ROS 原始数据'}
                </span>
                <span>渲染 {report.render_fps ?? 0} FPS · 参考平面 z = 0</span>
              </div>
            </section>
            <aside className="inspector">
              {source === 'map' && <NavigationStatus displays={data.displays} now={now} />}
              <div className="inspector-tabs" role="tablist" aria-label="工作台面板">
                {[
                  { id: 'layers', title: '图层' },
                  ...(goalsEnabled ? [{ id: 'goal', title: '目标点' }] : []),
                ].map((item) => (
                  <button
                    key={item.id}
                    role="tab"
                    aria-selected={tab === item.id}
                    className={tab === item.id ? 'selected' : ''}
                    onClick={() => setTab(item.id)}
                  >
                    {item.title}
                  </button>
                ))}
              </div>
              {tab === 'layers' && (
                <LayerPanel
                  config={config}
                  displays={data.displays}
                  visible={visible}
                  errors={report.errors}
                  info={report.info}
                  styles={styles}
                  now={now}
                  onToggle={toggleLayer}
                  onSetAll={(show) =>
                    commitVisible(new Set(show ? layers.map((layer) => layer.id) : []))
                  }
                  onReset={resetLayers}
                  onStyle={changeStyle}
                />
              )}
              {tab === 'goal' && goalsEnabled && (
                <GoalPanel
                  config={config}
                  goal={goal}
                  connected={data.connected}
                  picking={tool === 'goal'}
                  onGoal={setGoal}
                  onPick={() => setTool('goal')}
                  onError={showNotice}
                  onPublished={showNotice}
                />
              )}
              {tab === 'goal' && goalsEnabled && (
                <QueuePanel
                  config={config}
                  goal={goal}
                  queue={data.queue}
                  connected={data.connected}
                  onClearDraft={() => setGoal(undefined)}
                  onError={showNotice}
                  onInfo={showNotice}
                />
              )}
            </aside>
          </div>
        )}
        {page === 'plot' && (
          <PlotPage store={data.plotStore} connected={data.connected} plots={plots} />
        )}
        {page === 'data' && (
          <DataPage
            displays={data.displays}
            connected={data.connected && pageVisible}
            now={now}
            onPlot={(topic) => {
              plots.actions.watch(topic);
              setPage('plot');
            }}
          />
        )}
        {page === 'settings' && <SettingsPage config={config} reconnect={data.reconnect} />}
      </main>
    </div>
  );
}
