# 版本与工程边界

本目录是 Astra Navigation 的独立 Git 仓库，不继承老机历史，管理 `vln_demo`、`lidar_navigation`、`hiking_deploy_g1`、`zixuan.yang-dev`、`g1_sensor_recorder` 及其已跟踪依赖。子目录不使用嵌套 `.git`、gitlink或共享外部索引。

- 当前使用 `master` 主分支，检查通过的更新直接在主分支做正式提交；新机独立保存后续历史，不与老机共享 `.git`、索引或工作树。不为提交切换运行目录。
- 测试通过后做中文正式提交，只提交本任务源码、测试、配置模板和当前说明。检查暂存清单，不混入并行修改。备份和标签不能代替正式提交。
- 部署对应正式提交；提交、构建、部署与实机移动是不同操作。文档修改不需重建或重启服务。
- 外部 `/home/unitree/pihai`、`/home/unitree/jiarun/G1_of_Astra_ws`、`/home/unitree/zixuan.yang` 和 `/home/unitree/zixuan.yang-dev` 为独立工程，不写入、覆盖或重启。
- 雷达按jiarun源码同步，保留本地Codex目标、队列和回执接口；传感器按需选择性导入。本地副本使用独立build/install，不能与外部副本同时采集同一设备。
- 来源清单保留在 `WORKSPACE_MANIFEST.json`、`lidar_navigation/IMPORT_MANIFEST.json`、`lidar_navigation/UPSTREAM_SYNC_MANIFEST.json` 和 `zixuan.yang-dev/SENSOR_IMPORT_MANIFEST.json`；它们用于溯源，不代表运行部署状态。
- 凭据、实际API/高德配置、环境、模型资产、build/install、日志、录制、图片、trace和备份不入库。保留模板，不删除用户数据来清理说明。
- 版本历史用 `git log`、`git show` 查询；当前文档只描述现行操作，不保留开发流水和候选版本叙事。

当前实际目录为 `/home/unitree/astra-navigation`；旧目录名是兼容链接，两者指向同一仓库和同一 `master` 主分支，不是独立工作树。
