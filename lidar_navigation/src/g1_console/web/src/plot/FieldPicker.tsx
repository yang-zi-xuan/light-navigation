// 左侧话题与字段列表：浏览 ROS 图中的话题，订阅后按字段加入曲线。

import { useEffect, useMemo, useState } from 'react';
import { get } from '../api/client';
import type { PlotTopicInfo, Topic } from '../api/types';
import { formatValue } from './plotStats';
import type { PlotStore } from './plotStore';
import Icon from '../components/Icon';

type TopicRow = Topic & { plottable?: boolean };

type Props = {
  store: PlotStore;
  version: number;
  connected: boolean;
  topics: string[]; // 当前布局需要服务器持有的话题。
  watching: string[];
  usedTopics: string[]; // 已被图表序列使用的话题，不能直接取消。
  info: Record<string, PlotTopicInfo>;
  errors: Record<string, string>;
  onAdd: (topic: string, path: string) => void;
  onWatch: (topic: string) => void;
  onUnwatch: (topic: string) => void;
};

// 把字段路径按第一级名称分组，根级标量放进“其他”。
function groupFields(fields: string[]) {
  const groups = new Map<string, string[]>();
  for (const path of fields) {
    const head = path.includes('.') ? path.split('.')[0] : '其他';
    groups.set(head, [...(groups.get(head) ?? []), path]);
  }
  return [...groups];
}

// 左栏：已订阅话题的字段树与全部话题搜索；点击字段加入当前图表。
export default function FieldPicker(props: Props) {
  const [query, setQuery] = useState(''),
    [graph, setGraph] = useState<TopicRow[]>([]),
    [error, setError] = useState('');

  useEffect(() => {
    // 进入页面和连接恢复时读取 ROS 图，之后每 5 s 刷新一次以发现新启动的节点。
    if (!props.connected) return;
    let alive = true;
    const load = () =>
      get<{ topics: TopicRow[] }>('/topics')
        .then((value) => alive && (setGraph(value.topics), setError('')))
        .catch((e) => alive && setError(e.message));
    void load();
    const timer = setInterval(load, 5000);
    return () => {
      alive = false;
      clearInterval(timer);
    };
  }, [props.connected]);

  const needle = query.trim().toLowerCase();
  const subscribed = props.topics;
  const available = useMemo(
    () =>
      graph
        .filter((topic) => !subscribed.includes(topic.name))
        .filter(
          (topic) => !needle || (topic.name + topic.types.join()).toLowerCase().includes(needle),
        )
        .sort(
          (a, b) =>
            Number(b.plottable !== false) - Number(a.plottable !== false) ||
            a.name.localeCompare(b.name),
        ),
    [graph, subscribed, needle],
  );

  return (
    <aside className="field-picker" aria-label="话题与字段">
      <label className="search">
        <span>搜索话题或字段</span>
        <input
          value={query}
          onChange={(e) => setQuery(e.target.value)}
          placeholder="例如 imu、odom、velocity"
        />
      </label>

      <h3>
        已订阅 <span className="count-tag">{subscribed.length}</span>
      </h3>
      {!subscribed.length && (
        <p className="hint">从下方“全部话题”点击一个话题，字段会显示在这里。</p>
      )}
      {subscribed.map((topic) => {
        const fields = (props.store.fields.get(topic) ?? []).filter(
          (path) =>
            !needle || path.toLowerCase().includes(needle) || topic.toLowerCase().includes(needle),
        );
        const latest = props.store.samples.get(topic)?.at(-1)?.[1] ?? {};
        const status = props.info[topic];
        const removable = props.watching.includes(topic) && !props.usedTopics.includes(topic);
        return (
          <details className="topic-fields" key={topic} open>
            <summary>
              <strong title={topic}>{topic}</strong>
              <small>
                {props.errors[topic]
                  ? '订阅失败'
                  : status?.rate_hz
                    ? status.rate_hz.toFixed(1) + ' Hz'
                    : fields.length
                      ? '无新数据'
                      : '等待数据'}
              </small>
            </summary>
            {props.errors[topic] && <p className="field-error">{props.errors[topic]}</p>}
            {removable && (
              <button className="link-button" onClick={() => props.onUnwatch(topic)}>
                取消订阅
              </button>
            )}
            {status?.truncated && (
              <p className="hint">字段较多，只列出前 {status.fields.length} 项。</p>
            )}
            {groupFields(fields).map(([group, paths]) => (
              <details key={group} open={paths.length <= 12 || !!needle}>
                <summary>
                  {group} <small>{paths.length}</small>
                </summary>
                <ul>
                  {paths.map((path) => (
                    <li key={path}>
                      <button
                        title={'加入曲线：' + path}
                        aria-label={'加入曲线 ' + topic + ' ' + path}
                        onClick={() => props.onAdd(topic, path)}
                      >
                        <span>
                          {path.startsWith(group + '.') ? path.slice(group.length + 1) : path}
                        </span>
                        <code>{formatValue(latest[path])}</code>
                        <Icon name="plus" size={13} />
                      </button>
                    </li>
                  ))}
                </ul>
              </details>
            ))}
          </details>
        );
      })}

      <h3>
        全部话题 <span className="count-tag">{available.length}</span>
      </h3>
      {error && <p className="notice error">{error}</p>}
      <ul className="graph-topics">
        {available.map((topic) => {
          const blocked = topic.plottable === false;
          return (
            <li key={topic.name}>
              <button
                disabled={blocked}
                title={blocked ? '点云、图像、地图和 Marker 通过工作台图层显示' : '订阅并查看字段'}
                onClick={() => props.onWatch(topic.name)}
              >
                <strong>{topic.name}</strong>
                <small>
                  {topic.types.map((t) => t.split('/').pop()).join(', ')}
                  {topic.publishers === 0 ? ' · 无发布者' : ''}
                </small>
              </button>
            </li>
          );
        })}
      </ul>
    </aside>
  );
}
