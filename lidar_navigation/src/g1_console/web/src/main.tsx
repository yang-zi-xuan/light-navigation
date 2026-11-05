// React 挂载入口；页面样式与应用状态在各自模块维护。

import React from 'react';
import { createRoot } from 'react-dom/client';
import App from './App';
import './styles.css';
// 把 App 挂载到 HTML 的 root；StrictMode 会检查开发期重复挂载时的连接与资源清理。
createRoot(document.getElementById('root')!).render(
  <React.StrictMode>
    <App />
  </React.StrictMode>,
);
