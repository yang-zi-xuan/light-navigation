# 任务入口

- 导航任务遵守 [vln_demo/CODEX.md](vln_demo/CODEX.md) 和当前挂载工具的参数定义；MCP 已提供同一份说明时无需重复读取。只接收信息和下发指令，不转入开发或排障。
- 用户明确要求开发、排查或配置时，按 [VERSIONING.md](VERSIONING.md) 的工作区、验证和正式提交要求执行。
- 设备由操作员在任务前按 [WORKSPACE_STARTUP.md](WORKSPACE_STARTUP.md) 准备；导航模型无需读取启动说明。

## 开发工作区

- 本目录为 Astra Navigation 独立 Git 仓库，不继承老机历史，子项目不建嵌套 `.git`。更新直接提交到 `master` 主分支；不在运行目录切换或回退代码。边界见 [VERSIONING.md](VERSIONING.md)。
- 检查通过后，将本任务改动做中文正式提交；部署对应正式提交。检查暂存清单，不混入并行任务。不能提交时说明原因和剩余文件。
- 不写入、覆盖或重启外部 `/home/unitree/pihai`、原始 `zixuan.yang` / `zixuan.yang-dev` 工程。传感器使用本检出目录及独立 overlay，不同副本不得同时采集同一设备。
- 不提交凭据、实际高德/API配置、录制数据、图片、日志、build/install或备份；保留配置模板。文档整理不重建、不重启设备；构建和离线验证不代表已部署或获准实机移动。

## 实现边界

- 雷达定位、地图、规划、跟踪和队列以 `/home/unitree/jiarun/G1_of_Astra_ws` 为准，保留 Longan/Codex 目标与回执适配。历史障碍使用 map_bridge 的世界 XYZ 快照，不在 FusionState 再积累二维历史。
- 沿用既有底层运控，不另写雷达规划器、速度守卫或控制链；不用 `zijigan` 启动/恢复导航。前/后/侧/偏航编码为 `1.0/0.6/0.5/1.57`，跟踪偏航读取 `forward.max_yaw_command_rad_s=0.8`。
- 不恢复额外运动许可：owner/地图会话/目标代次与旧指令身份、LIO有效性/2秒年龄、管理器0.5秒心跳/SDK0.25秒状态、融合规划SDF2秒/odom0.5秒新鲜度。不得改名或放宽阈值保留。jiarun原有odom/速度时效、数值与轨迹检查，以及手柄、急停、暂停/停止、输出互斥仍保留；身份仅关联回执和取消范围。
