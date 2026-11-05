# ROGMap

来源见工作区 `IMPORT_MANIFEST.json` 和 `UPSTREAM_SYNC_MANIFEST.json`，保留上游 LGPL 许可证。ProbMap 保存局部三维概率，通过 `/rog_map/occ` 供 map_bridge 投影；不累积长期历史。

输入保留最新完整点云/位姿快照，忙时覆盖等待槽；无新输入不重复计算。可视化导出独立串行回调，默认 5 Hz。局部实际分配 505×505×13 格，射线与导出 XY 范围为正负 25 米。

`fading_time_cnt=10`：只有 hit 刷新计数，最后命中后的第 11 次已处理更新转为 unknown。没有新输入时计数不增长，unknown 不能当作真实 free。

`/rog_map/ray_evidence` 提供真实逐高度 hit/free，默认最多 10 Hz、40000 hit/20000 free，详见 [射线契约](RAY_EVIDENCE_DESIGN.md)。缺观测、衰减、遮挡或省略不构成删除历史的证据。

本包没有有效膨胀地图输出；`isLineFree(use_inf_map=true)` 明确失败，不发布 inf_occ/inf_unk。Foxy 构建声明 tf2_ros/tf2_msgs 并使用 --no-undefined。回归入口为 test_latest_cloud、test_ray_evidence。
