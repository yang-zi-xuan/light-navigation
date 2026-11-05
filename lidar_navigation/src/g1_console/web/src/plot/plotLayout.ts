// 曲线页布局：图表、序列和监视话题的数据结构、颜色分配与本地保存。

export type SeriesDef = {
  id: string;
  topic: string;
  path: string;
  color: string; // 序列创建时固定，之后增删其他序列不改变它的颜色。
  hidden?: boolean;
};

export type PanelDef = {
  id: string;
  mode: 'time' | 'xy'; // xy 模式用第一条序列作 X、第二条作 Y。
  series: SeriesDef[];
  yMin?: number; // 锁定的纵轴范围；缺省时自动缩放。
  yMax?: number;
};

export type Layout = {
  panels: PanelDef[];
  windowSeconds: number;
  watching: string[]; // 只浏览字段、尚未加入曲线的订阅话题。
  active: string; // 字段列表点击后加入的图表。
};

// 分类色按固定顺序取用；已通过 dataviz 校验：相邻色对的色觉差异和常规视觉差异达标。
export const SERIES_COLORS = [
  '#2a78d6',
  '#eb6834',
  '#1baf7a',
  '#eda100',
  '#e87ba4',
  '#008300',
  '#6250d6',
  '#e34948',
];
export const MAX_SERIES = SERIES_COLORS.length; // 单个图表序列上限。
export const MAX_PANELS = 4;
export const WINDOWS = [5, 10, 30, 60, 120];

// 真实数据工作台使用独立存储版本，首次进入从空布局选择当前 ROS 图中的话题。
const STORAGE_KEY = 'g1.console.plotLayout.v2';

let counter = 0;
// 生成页面内唯一的图表或序列标识。
export function newId(prefix: string) {
  counter += 1;
  return prefix + Date.now().toString(36) + counter;
}

// 一个空图表。
export function emptyPanel(): PanelDef {
  return { id: newId('p'), mode: 'time', series: [] };
}

// 首次进入时只有一个空图表，窗口 30 s。
export function defaultLayout(): Layout {
  const panel = emptyPanel();
  return { panels: [panel], windowSeconds: 30, watching: [], active: panel.id };
}

// 从 localStorage 读取布局并校验结构；损坏时回到默认布局。
export function loadLayout(): Layout {
  try {
    const value = JSON.parse(localStorage.getItem(STORAGE_KEY) || 'null');
    if (
      value &&
      Array.isArray(value.panels) &&
      value.panels.length &&
      value.panels.length <= MAX_PANELS &&
      WINDOWS.includes(value.windowSeconds) &&
      Array.isArray(value.watching)
    ) {
      const layout = value as Layout;
      if (!layout.panels.some((panel) => panel.id === layout.active))
        layout.active = layout.panels[0].id;
      return layout;
    }
  } catch {
    /* 解析失败时使用默认布局 */
  }
  return defaultLayout();
}

// 保存布局；存储不可用时保持页面内状态。
export function saveLayout(layout: Layout) {
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(layout));
  } catch {
    /* 隐私模式等场景无法写入本地存储 */
  }
}

// 把字段加入图表；同一图表内重复字段不再添加，超过颜色数量上限时返回原布局。
export function addSeries(layout: Layout, panelId: string, topic: string, path: string): Layout {
  const panel = layout.panels.find((item) => item.id === panelId);
  if (!panel || panel.series.length >= MAX_SERIES) return layout;
  if (panel.series.some((item) => item.topic === topic && item.path === path)) return layout;
  const used = new Set(panel.series.map((item) => item.color));
  const color = SERIES_COLORS.find((c) => !used.has(c)) ?? SERIES_COLORS[0];
  const series: SeriesDef = { id: newId('s'), topic, path, color };
  return {
    ...layout,
    panels: layout.panels.map((item) =>
      item.id === panelId ? { ...item, series: [...item.series, series] } : item,
    ),
  };
}

// 更新指定图表。
export function updatePanel(layout: Layout, panelId: string, patch: Partial<PanelDef>): Layout {
  return {
    ...layout,
    panels: layout.panels.map((item) => (item.id === panelId ? { ...item, ...patch } : item)),
  };
}

// 删除图表中的一条序列。
export function removeSeries(layout: Layout, panelId: string, seriesId: string): Layout {
  const panel = layout.panels.find((item) => item.id === panelId);
  return panel
    ? updatePanel(layout, panelId, { series: panel.series.filter((item) => item.id !== seriesId) })
    : layout;
}

// 切换序列显示。
export function toggleSeries(layout: Layout, panelId: string, seriesId: string): Layout {
  const panel = layout.panels.find((item) => item.id === panelId);
  return panel
    ? updatePanel(layout, panelId, {
        series: panel.series.map((item) =>
          item.id === seriesId ? { ...item, hidden: !item.hidden } : item,
        ),
      })
    : layout;
}

// 布局需要服务器持有的全部话题：图表序列所用话题与监视话题的并集。
export function desiredTopics(layout: Layout): string[] {
  return [
    ...new Set([
      ...layout.panels.flatMap((panel) =>
        panel.series.filter((s) => !s.hidden).map((s) => s.topic),
      ),
      ...layout.watching,
    ]),
  ];
}
