// 前端开发服务器与同源 API 代理配置。

import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

export default defineConfig({
  plugins: [react()], // React 源码与 JSX 编译插件。
  server: {
    strictPort: true, // 端口占用时直接报错，避免自动使用 BPX 的端口。
    port: 5175, // 仅供前端开发页面使用的端口。
    proxy: {
      '/api': {
        target: 'http://127.0.0.1:8875', // 固定控制台 HTTP 边界。
        ws: true, // 同一路径代理只读 WebSocket 遥测。
      },
    },
  },
});
