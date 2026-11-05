// 只读话题与消息检查、TF 坐标系树；长数组仅在页面展示时缩略。

import { useEffect, useMemo, useState } from 'react';
import { get } from '../api/client';
import { ageText, displayAge } from '../api/displayAge';
import type { Display, TfFrame, Topic } from '../api/types';

type Props = {
  displays: Map<string, Display>;
  connected: boolean;
  now: number;
  onPlot: (topic: string) => void;
};

type TopicRow = Topic & { plottable?: boolean };

type TreeNode = { name: string; frame?: TfFrame; children: TreeNode[] };

// 由 frame 与 parent 关系构造森林；只作为 parent 出现的坐标系也成为节点。
function buildTree(frames: TfFrame[]): TreeNode[] {
  const nodes = new Map<string, TreeNode>();
  const node = (name: string) => {
    if (!nodes.has(name)) nodes.set(name, { name, children: [] });
    return nodes.get(name)!;
  };
  for (const frame of frames) {
    node(frame.frame).frame = frame;
    if (frame.parent) node(frame.parent).children.push(node(frame.frame));
  }
  const children = new Set(frames.map((frame) => frame.frame));
  return [...nodes.values()].filter((item) => !children.has(item.name));
}

// 递归渲染一个坐标系及其子坐标系，缩进表示父子关系。
function TreeRow({ item, depth }: { item: TreeNode; depth: number }) {
  const frame = item.frame;
  return (
    <>
      <tr>
        <th scope="row" style={{ paddingLeft: 10 + depth * 18 }}>
          {item.name}
        </th>
        <td>
          {frame
            ? frame.static
              ? '静态'
              : frame.rate_hz
                ? frame.rate_hz.toFixed(1) + ' Hz'
                : '—'
            : '根'}
        </td>
        <td>{frame?.age_seconds != null ? frame.age_seconds.toFixed(2) + ' s' : '—'}</td>
        <td>{frame?.broadcaster || '—'}</td>
      </tr>
      {item.children.map((child) => (
        <TreeRow key={child.name} item={child} depth={depth + 1} />
      ))}
    </>
  );
}

// 读取 ROS 图并筛选列表；选中后展示该 Topic 已有显示缓存的类型、frame、频率、年龄和消息。
export default function DataPage({ displays, connected, now, onPlot }: Props) {
  const [tab, setTab] = useState<'topics' | 'tf'>('topics'),
    [topics, setTopics] = useState<TopicRow[]>([]),
    [frames, setFrames] = useState<TfFrame[]>([]),
    [query, setQuery] = useState(''),
    [selected, setSelected] = useState(''),
    [error, setError] = useState('');
  useEffect(() => {
    // 挂载和连接恢复后读取 ROS 图与 TF，每 3 s 刷新；配置外 Topic 可列出，但没有显示订阅缓存时不会产生消息详情。
    if (!connected) return;
    let alive = true;
    const load = async () => {
      try {
        const [graph, tree] = await Promise.all([
          get<{ topics: TopicRow[] }>('/topics'),
          get<{ frames: TfFrame[] }>('/tf'),
        ]);
        if (!alive) return;
        setTopics(graph.topics);
        setFrames(tree.frames);
        setError('');
      } catch (e) {
        if (alive) setError((e as Error).message);
      }
    };
    void load();
    const timer = setInterval(load, 3000);
    return () => {
      alive = false;
      clearInterval(timer);
    };
  }, [connected]);
  // 同一话题可在不同 fixed_frame 的视图中出现；数据页按话题合并，场景仍按 layer_id 隔离。
  const topicDisplays = useMemo(
    () => new Map([...displays.values()].map((display) => [display.topic, display])),
    [displays],
  );
  const message = topicDisplays.get(selected);
  const tree = useMemo(() => buildTree(frames), [frames]);
  const chosen = topics.find((t) => t.name === selected);
  return (
    <div className="data-page">
      <div className="page-heading">
        <div>
          <h1>数据与话题</h1>
          <p>查看 ROS 图、消息来源与坐标系关系。这里只读。</p>
        </div>
        <div className="segmented" role="tablist" aria-label="数据视图">
          <button
            role="tab"
            aria-selected={tab === 'topics'}
            className={tab === 'topics' ? 'selected' : ''}
            onClick={() => setTab('topics')}
          >
            话题 <small>{topics.length}</small>
          </button>
          <button
            role="tab"
            aria-selected={tab === 'tf'}
            className={tab === 'tf' ? 'selected' : ''}
            onClick={() => setTab('tf')}
          >
            坐标系 <small>{frames.length}</small>
          </button>
        </div>
      </div>
      {error && <p className="notice error">{error}</p>}
      {tab === 'tf' ? (
        <section className="tf-section">
          {frames.length ? (
            <table className="tf-table">
              <thead>
                <tr>
                  <th scope="col">坐标系</th>
                  <th scope="col">更新频率</th>
                  <th scope="col">数据年龄</th>
                  <th scope="col">发布者</th>
                </tr>
              </thead>
              <tbody>
                {tree.map((root) => (
                  <TreeRow key={root.name} item={root} depth={0} />
                ))}
              </tbody>
            </table>
          ) : (
            <p className="empty">尚未收到 TF。控制台只读取 /tf 与 /tf_static，不会补造变换。</p>
          )}
        </section>
      ) : (
        <div className="data-layout">
          <section className="topic-list">
            <label className="search">
              <span>筛选话题</span>
              <input
                value={query}
                onChange={(e) => setQuery(e.target.value)}
                placeholder="/cloud、map、control…"
              />
            </label>
            {topics
              .filter((t) => t.name.includes(query))
              .map((t) => {
                const display = topicDisplays.get(t.name);
                return (
                  <button
                    className={'topic-row ' + (selected === t.name ? 'selected' : '')}
                    key={t.name}
                    onClick={() => setSelected(t.name)}
                  >
                    <strong>{t.name}</strong>
                    <small>{t.types.join(', ')}</small>
                    <span>
                      {display
                        ? (display.rate_hz ? display.rate_hz.toFixed(1) + ' Hz · ' : '') +
                          ageText(displayAge(display, now))
                        : t.publishers === 0
                          ? '无发布者'
                          : 'ROS 图 · ' + t.publishers + ' 个发布者'}
                    </span>
                  </button>
                );
              })}
          </section>
          <section className="message-detail">
            <h2>{selected || '选择一个话题'}</h2>
            {chosen?.plottable && (
              <button className="button compact" onClick={() => onPlot(chosen.name)}>
                在曲线页查看字段
              </button>
            )}
            {message ? (
              <>
                <dl className="detail-list">
                  <div>
                    <dt>消息类型</dt>
                    <dd>{message.source_type || message.type}</dd>
                  </div>
                  <div>
                    <dt>坐标系</dt>
                    <dd>{message.frame || '无 header'}</dd>
                  </div>
                  <div>
                    <dt>显示状态</dt>
                    <dd>{message.error || '已接收'}</dd>
                  </div>
                  <div>
                    <dt>接收频率</dt>
                    <dd>{message.rate_hz ? message.rate_hz.toFixed(1) + ' Hz' : '单次消息'}</dd>
                  </div>
                  <div>
                    <dt>数据接收距今</dt>
                    <dd>{ageText(displayAge(message, now))}</dd>
                  </div>
                </dl>
                <pre>
                  {JSON.stringify(
                    message.message,
                    // JSON 展示时隐藏 base64 正文，超过 32 项的数组只展示前 8 项；不改写原缓存。
                    (key, value) =>
                      key === 'data' && typeof value === 'string'
                        ? '[二进制数据 ' + value.length + ' 字符]'
                        : Array.isArray(value) && value.length > 32
                          ? [...value.slice(0, 8), '… 共 ' + value.length + ' 项']
                          : value,
                    2,
                  )}
                </pre>
              </>
            ) : (
              <p className="empty">
                {selected
                  ? chosen?.plottable
                    ? '该话题没有加入图层。点击上方按钮，在曲线页查看数值字段。'
                    : '该话题未加入当前显示配置。可在 ROS 工具中查看原始消息。'
                  : '左侧选择话题，查看类型和已订阅的消息。'}
              </p>
            )}
          </section>
        </div>
      )}
    </div>
  );
}
