# 空间记忆与任务查询服务

15 号 G1 使用 LIO 的逐帧配准回波积累点池，机体读取器提供实测关节与手指状态。雷达启动时默认在 G1 本机提供完整几何、任务图片和命名位置查询。Windows 可作为独立的可选查询端。

## 机端正常使用

继续使用原有入口。只读采集和观察模式在 Astra 根目录执行：

```bash
bash robot_stack.sh start
bash robot_stack.sh status
bash robot_stack.sh spatial-status
bash robot_stack.sh logs
```

`robot_stack.sh start` 经 `start_g1_15_observe.sh` 进入 `fusion_control.sh start --no-actuate`，默认准备空间地图和机体反馈。直接使用 `fusion_control.sh` 的定位导航模式以及 `sonic_radar.sh` 时也默认准备相同空间实例。迁移现场已有自有纯 LIO 时，观察入口使用经过身份和 ROS 域核验的复用分支，原规划、观察节点和 console 照常启动，`localization:=false` 保留既有 LIO。该分支只检查其他冲突，不执行雷达接替清理。退出观察组保留 LIO，`robot_stack.sh stop` 才结束这两个所属单元。只启动 SONIC 运控的分支不启动空间或定位。直接调用 `fusion_control.sh start` 仍保留原先的运动输出默认值，操作方式见主启动手册。

空间进程由 `spatial_memory/scripts/services.py` 管理。板卡必须匹配 15 号机序列号。管理器用文件锁串行检查机体、地图和本机查询三个角色，复用同一工作区的现有单元。发现单元所有权冲突时拒绝重复启动。启动失败时，管理器回收本次新建的单元，保留此前已运行的实例。

雷达入口和 `robot_stack.sh spatial-query-start` 会核对本机查询进程已加载的代码及指腹模型版本。版本匹配时保留查询进程和已有视图。版本变更时重启 `astra-spatial-query`，重新取图可生成新的 `view_ref`。在 `robot_stack.sh spatial-status` 的查询单元中，`source_revision_current` 表示运行版本与磁盘版本是否一致。

从全停状态使用 SONIC 时，先启动实机运控，再执行 `bash lidar_navigation/scripts/sonic_radar.sh`。在 15 号机上，第二条命令准备 Mid360s、任务工具桥、点池、机体反馈与本机查询服务，随后由导航的 `localization.launch.py` 启动一份 `point_lio_enhance_node`。空间地图等待这个定位节点的 `/cloud_registered`、`/Odometry_to_base_link` 与 `/point_lio_enhance/lio_info`。机体反馈读取器不提供 LIO。更换定位会话后，已有任务标记需在新地图中复核。

退出雷达终端时保留空间点池和本机查询服务。定位会话和数据新鲜度决定旧坐标能否继续使用。可在机器人工作区运行 `bash robot_stack.sh spatial-query-stop` 单独停止本机查询，再用 `bash robot_stack.sh spatial-query-start` 恢复。显式结束整套采集使用以下命令。

```bash
bash robot_stack.sh stop
```

该命令停止此入口拥有的查询、地图、机体、采集与观察单元，以及迁移时已有的自有纯定位单元。它不会停止不属于本 checkout 的进程。`fusion_control.sh pause` 和 `stop` 保持原来的运动暂停语义，空间地图不因暂停而删除。

仅需重新加载机体或手部读取参数：

```bash
bash robot_stack.sh body-reload
bash robot_stack.sh spatial-status
```

此操作只停止并重新启动 `astra-spatial-body`，保留地图、bridge、LIO。`config/hands.sh` 使用 15 号机 FTDI 的 if02 左手和 if01 右手，优先读取共享同用户 broker。空闲串口回退仅以 FC03 读取位置寄存器，禁止写目标、力或使能。手指网格映射继续标记为 `unitree_sim_uncalibrated`。

机端另有 console 网页部署记录。原版网页显示最近 10 秒内的关节和指姿留存，当前机体与手部查询的有效期见 [任务工具说明](src/g1_spatial_memory/TASK_TOOLS.md)。Astra 的 console 启动脚本优先从 `spatial_memory/install/console-web` 读取页面。复现该版网页时，使用 15 号机原生产 console 的 web 源码，在 web 目录应用 `spatial_memory/scripts/console-feedback.patch`，执行 `npm ci` 和 `npm run build`，将生成的入口和 assets 连同原版 g1-model 资源放入该目录。

## 进程、端口与数据

| 位置 | 内容 | 所属资源 |
| --- | --- | --- |
| 机器人既有定位 | `/cloud_registered` 与 `/Odometry_to_base_link` | 原定位导航入口 |
| 机器人空间采集 | 实测点池及 scene bridge | `astra-spatial-memory`，loopback 18765 |
| 机器人机体反馈 | 关节与手指只读状态 | `astra-spatial-body` |
| 机器人本机任务查询 | 默认随雷达启动，提供完整几何、图片和标记查询 | `astra-spatial-query`，`127.0.0.1:9231` |
| 可选工作站任务查询 | 单独的图片、像素回查和工作站标记 | 工作站 `127.0.0.1:9228`，机器人反向转发端口 9228 至 9230 |
| 机器人模型工具 | 原空间查询和新增任务工具 | `robot_stack.sh spatial-mcp` stdio |

本机查询直接访问机器人 `127.0.0.1:18765` 的场景桥，机器人回环端口 `9231` 专供本机查询服务。启用 Windows 查询时，监督程序通过同一 SSH 连接将工作站回环端口 `18765` 转发至机端场景桥，并从机器人的 `9228` 至 `9230` 选择空闲端口反向转发至工作站查询服务。当前任务端点保存在机端 `~/.cache/g1-spatial-tasks/endpoint.json`，工作站候选端点另存为 `workstation-endpoint.json`。MCP 在调用时读取当前端点并通过 `/health` 核对实例标识，`G1_SPATIAL_TASK_URL_OVERRIDE` 可显式指定查询端点。用 `bash robot_stack.sh spatial-status` 查看当前服务。[任务工具使用说明](src/g1_spatial_memory/TASK_TOOLS.md)

G1 本机任务标记保存在 `~/.local/share/g1-spatial-tasks`。Windows 原有标记留在工作区 `.local_data/spatial_tasks`，监督日志在 `.runtime/spatial_task`。切换查询服务时两端的标记不会自动迁移。地图会话变化后，原会话标记的坐标需重新核实。工作站监督断开后仅向指定主机重连，手动停止监督会结束其创建的本地服务和隧道。

`GET /health` 返回服务标识 `g1-spatial-task`、当前会话、点数、块数和状态。`ready` 表示该会话可交付完整图；`loading` 表示几何同步未完成；`upstream_unavailable` 表示上游不可用。`POST /tools/call` 提供结构化工具调用。注册本身不启动定位，也不发送动作。

## 模型工具与视觉依据

项目 `.mcp.json` 和 `.codex/config.toml` 均注册 `bash robot_stack.sh spatial-mcp`。该子命令加载本工作区环境，从本机查询使用的源码目录运行 `spatial_memory_mcp.py` 并读取工具参数。客户端重新连接后可经 JSON-RPC stdio 获取最新工具定义。

手机图继续由现有 `robot_observe` 获取。模型先识别外观，再对照完整几何图，通过虚拟图像像素回查获得三维依据，给多个位置命名并查询到机身或指定连杆的相对坐标。手机像素与虚拟图像没有精确标定，不能直接套用像素。虚拟深度空洞表示未知。位置和连杆换算提供几何依据，接触、抓取及操作成功依靠实际反馈确认。

## 构建与迁移

```bash
bash spatial_memory/build.sh
```

本子工作区独立维护 `src`、`build`、`install` 和 `config`。运行用户为 `unitree`，`jiarun` 是 `/home/unitree/jiarun` 目录；构建不会更新其他工作区。`config/memory.yaml` 保留现场参数，包含 1 cm³ 至多 20 点、水平半径 4 m 和足底以上 1.8 m。更新前核对差异并备份，禁止用源码默认值覆盖现场调整。

选用 Windows 查询时，可将完整 `spatial_memory` 子目录复制到工作站，保留 `src/g1_spatial_memory`、`src/g1_console/web/public/g1-model` 与 `scripts` 相对布局。运行依赖为 Python、NumPy、Pillow 和 OpenSSH。默认 G1 本机路径由本机完成图像渲染。部署件包含 62 个官方模型文件。按照仓库 `VERSIONING.md`，Git 仅记录轻量清单和许可证，模型载荷由现有工作站官方目录可复现同步：

```powershell
py -3.13 scripts/sync_official_model.py C:/Users/23896/Desktop/study/G1_of_Astra/G1_of_Astra_ws/src/g1_console/web/public/g1-model
py -3.13 scripts/sync_official_model.py C:/Users/23896/Desktop/study/G1_of_Astra/G1_of_Astra_ws/src/g1_console/web/public/g1-model --check
```

同步程序先核验每个文件 SHA256，再复制有差异的载荷，并保留被替换内容的备份。仅复制 Git 内容时需要补齐这一步；完整已部署子树可直接迁移。

## 迁移与验证边界

旧独立空间启动脚本已逐份备份后移除。存量三个 systemd 单元通过 runtime drop-in 更新内部运行命令，`daemon-reload` 不重启当前进程。旧纯定位单元仅保留可恢复运行体，后续定位使用正常导航入口。迁移证据、PID 与会话核对和原文件备份位于忽略的 `.runtime/spatial-task-validation` 及 `.migration_backups`。

入口测试使用临时 checkout、假 ROS 命令、隔离锁和伪服务，覆盖默认接入、重复启动、所有权、失败回滚及两条 SONIC 启动顺序。构建与 MCP 只读查询另有实测。当前现场定位组合启动没有重新执行，已有地图保持运行；不能把隔离测试视作新的实机运动验收。
