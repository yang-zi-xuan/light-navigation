# Web 工程配置字段

对应 `package.json`、`tsconfig.json`、`.prettierrc.json` 与 `vite.config.ts`。严格 JSON 保持有效语法，逐项说明放在本页。`package-lock.json` 固定依赖版本。

## package.json

| 字段路径 | 含义 |
| --- | --- |
| `$.name` | npm 工程名称。 |
| `$.version` | 当前控制台工程版本。 |
| `$.private` | 阻止将该本地工程意外发布为 npm 包。 |
| `$.type` | 使用 ES module 解释工程模块。 |
| `$.scripts.dev` | 启动仅绑定本机的 Vite 开发服务器。 |
| `$.scripts.build` | 先运行 TypeScript 工程检查，再生成前端静态资源。 |
| `$.scripts.test` | 运行现有 Vitest 测试。 |
| `$.scripts.format` | 按包内 Prettier 配置整理维护文件。 |
| `$.scripts.format:check` | 只检查同一组文件的格式。 |
| `$.dependencies.react` | 页面组件与状态运行库版本。 |
| `$.dependencies.react-dom` | 浏览器 DOM 渲染库版本。 |
| `$.dependencies.three` | 三维渲染运行库版本。 |
| `$.dependencies.fflate` | 地图网页副本的 zlib 无损解压库，固定复用已有锁文件中的 0.8.3，恢复为 Int8Array。 |
| `$.devDependencies.@types/react` | React TypeScript 类型版本。 |
| `$.devDependencies.@types/react-dom` | DOM 渲染 TypeScript 类型版本。 |
| `$.devDependencies.@types/three` | Three TypeScript 类型版本。 |
| `$.devDependencies.@vitejs/plugin-react` | React 编译插件版本。 |
| `$.devDependencies.vite` | 开发服务器和静态构建工具版本。 |
| `$.devDependencies.typescript` | TypeScript 类型检查工具版本。 |
| `$.devDependencies.vitest` | 前端测试运行器版本。 |
| `$.devDependencies.prettier` | 格式化工具版本。 |

## tsconfig.json

| 字段路径 | 含义 |
| --- | --- |
| `$.compilerOptions.target` | TypeScript 目标 JavaScript 语言级别。 |
| `$.compilerOptions.lib[]` | 允许使用的 ECMAScript 和浏览器类型库。 |
| `$.compilerOptions.module` | 保留 ESNext 模块供 Vite 处理。 |
| `$.compilerOptions.skipLibCheck` | 跳过依赖声明文件的内部类型检查。 |
| `$.compilerOptions.moduleResolution` | 按 bundler 规则解析模块。 |
| `$.compilerOptions.allowImportingTsExtensions` | 允许导入路径包含 TypeScript 扩展名。 |
| `$.compilerOptions.resolveJsonModule` | 允许带类型信息导入 JSON。 |
| `$.compilerOptions.isolatedModules` | 要求每个模块可独立转译。 |
| `$.compilerOptions.noEmit` | 类型检查不写出 JavaScript，由 Vite 负责构建。 |
| `$.compilerOptions.jsx` | 使用 React 自动 JSX runtime。 |
| `$.compilerOptions.strict` | 启用 TypeScript 严格检查。 |
| `$.compilerOptions.types[]` | 显式引入 Vite 客户端环境类型。 |
| `$.include[]` | 类型检查覆盖源码目录和 Vite 配置。 |

## .prettierrc.json

| 字段路径 | 含义 |
| --- | --- |
| `$.singleQuote` | 普通 JavaScript 字符串使用单引号排版。 |
| `$.trailingComma` | 在语法允许的位置保留尾逗号。 |
| `$.printWidth` | 自动换行参考宽度为 100 列。 |

## vite.config.ts

| 字段路径 | 含义 |
| --- | --- |
| `plugins[]` | React 源码和 JSX 编译插件。 |
| `server.strictPort` | true 表示端口占用时报错，保持与 BPX 开发端口隔离。 |
| `server.port` | 开发页面端口 5175。 |
| `server.proxy./api.target` | API 转发至本机控制台 HTTP 边界。 |
| `server.proxy./api.ws` | 同一路径允许代理只读 WebSocket 遥测。 |

开发代理只影响开发服务器，正式页面由控制台服务器同源提供。
