// 连接信息、访问令牌与高级可视化入口。

import { useState } from 'react';
import { setAccessToken } from '../api/client';
import type { Config } from '../api/types';
import { LEVEL_TEXT, PLOT_COVERAGE, RVIZ_COVERAGE, type CoverageItem } from './coverage';
import Icon from './Icon';

// 从当前 profile 展示连接与固定 frame 信息，并提供可选高级工作台链接及访问凭据重连入口。
export default function SettingsPage({
  config,
  reconnect,
}: {
  config?: Config;
  reconnect: () => void;
}) {
  const [access, setAccess] = useState('');
  return (
    <div className="settings-page">
      <div className="page-heading">
        <div>
          <h1>连接与设置</h1>
          <p>核对数据来源，选择适合当前工作的工具。</p>
        </div>
      </div>
      <div className="settings-grid">
        <section className="settings-section">
          <h2>当前环境</h2>
          <dl className="detail-list">
            <div>
              <dt>数据视图</dt>
              <dd>{config?.title || '等待配置'}</dd>
            </div>
            <div>
              <dt>运行模式</dt>
              <dd>{config?.mode || '未连接'}</dd>
            </div>
            <div>
              <dt>固定坐标系</dt>
              <dd>{config?.fixed_frame || '未取得'}</dd>
            </div>
            <div>
              <dt>通信方式</dt>
              <dd>ROS 2 Topics</dd>
            </div>
            <div>
              <dt>机身控制</dt>
              <dd>未接入，当前仅显示传感器和导航数据</dd>
            </div>
          </dl>
          <p className="note-box">
            {config?.description || '控制台只订阅与展示已配置的数据。'}{' '}
            原有雷达、定位和导航节点由现有流程启动。
          </p>
        </section>
        <section className="settings-section">
          <h2>高级可视化</h2>
          <p>Lichtblick 提供更多三维显示、图像、数据图表与消息分析面板。</p>
          <p className="hint">
            使用管理员配置的只读数据连接。部分 RViz 自定义插件需要专用 Web 扩展。
          </p>
          {config?.advanced_url ? (
            <a
              className="button"
              href={config.advanced_url}
              target="_blank"
              rel="noopener noreferrer"
            >
              打开 Lichtblick
              <Icon name="external" size={16} />
            </a>
          ) : (
            <p className="notice">尚未配置高级工作台地址。</p>
          )}
        </section>
        <section className="settings-section">
          <h2>访问令牌</h2>
          <p className="hint">服务器启用访问令牌时填写，仅保存在当前页面内存。</p>
          <label className="field">
            <span>访问令牌</span>
            <input
              type="password"
              autoComplete="off"
              value={access}
              onChange={(e) => setAccess(e.target.value)}
            />
          </label>
          <button
            className="button"
            onClick={() => {
              // 先更新只驻留内存的访问凭据，再重建页面会话，后续连接使用新的请求头。
              setAccessToken(access);
              reconnect();
            }}
          >
            应用并重新连接
          </button>
        </section>
      </div>
      <section className="settings-section coverage">
        <h2>显示与曲线能力</h2>
        <p className="hint">
          与 RViz 和 PlotJuggler
          的常用功能逐项对照。不提供的项目在界面中没有入口，需要时使用高级工作台。
        </p>
        {[
          ['RViz 显示与工具', RVIZ_COVERAGE],
          ['PlotJuggler 曲线调试', PLOT_COVERAGE],
        ].map(([title, items]) => (
          <table className="coverage-table" key={title as string}>
            <caption>{title as string}</caption>
            <thead>
              <tr>
                <th scope="col">功能</th>
                <th scope="col">状态</th>
                <th scope="col">范围与限制</th>
              </tr>
            </thead>
            <tbody>
              {(items as CoverageItem[]).map((item) => (
                <tr key={item.name}>
                  <th scope="row">{item.name}</th>
                  <td>
                    <span className={'level ' + item.level}>{LEVEL_TEXT[item.level]}</span>
                  </td>
                  <td>{item.note}</td>
                </tr>
              ))}
            </tbody>
          </table>
        ))}
      </section>
    </div>
  );
}
