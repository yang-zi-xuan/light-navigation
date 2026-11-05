# 本地 Console 部署

本包从旧机 `/home/unitree/jiarun/G1_of_Astra_ws/src/g1_console` 只读迁入，归本仓库管理，不依赖旧机 install 或 .venv。源目录没有独立 Git；原始文件 SHA256 和整体快照 SHA256 见 `MIGRATION_SOURCE_20261105.json`。本地适配保留该原始清单，用于比对来源。

- 默认加载当前雷达工作区 `install/g1_console`；独立构建可设置 `G1_CONSOLE_INSTALL_ROOT`。
- Python 默认使用当前雷达工作区 `.venv/bin/python`。新机使用 Python 3.8、系统 ROS Foxy 包和隔离安装的 `aiohttp==3.10.11`，也可设置 `G1_CONSOLE_PYTHON`。
- 默认 profile 只读。托管入口 `--no-actuate` 明确传 `--disable-goals`，覆盖任何启用目标的 profile；`--actuate` 传 `--enable-goals`。关闭后不创建目标发布者或队列写客户端。
- Console 不创建 SDK 桥，不自动发送目标；只在明确开启且网页操作时写导航目标/队列。
- `run_jiarun_console.sh` 名称用于兼容已有入口，实际使用本地包。`--check-only` 仅核查文件、导入路径与端口，不启动服务或 ROS 节点。

前端在 Windows 使用 `npm ci` 与完整 `npm run build`（TypeScript/Vite）重新构建，19 个测试文件、118 项测试通过。4 个产物 SHA256 与此前临时备用产物逐字节一致，已替换临时备用说明；部署记录见 `web/dist/DEPLOYMENT_ASSETS.json`。原始验证记录保存在本次同步目录的 `console-frontend-validation.json`。`web/dist`、`node_modules` 与 `.tools` 都是忽略的构建/依赖目录，不加入 Git。

后端本次离线验证：入口假包 8 项测试、配置/HTTP 假网关/ROS 初始化前目标开关 37 项测试通过；安装包导入与独立 artifact 的 `--check-only` 通过。没有启动真实 Console 服务、采集、导航或运控。
