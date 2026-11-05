# 滚动工作窗口

默认 `rolling_enabled=true`、`rolling_size_m=100`、`rolling_update_period_s=10`、`rolling_guard_margin_m=25`，分辨率 0.1 米。参数见 bringup/config/cloud_bridge_param.yaml，边长必须大于两倍余量且格数不超 sdf_map.max_cell_count。

后台单线程在栅格对齐的新中心构建 SDF，使用不可变世界占据和局部历史快照；准备期间旧活动图继续更新。主回调只短暂交换指针，旧大数组由后台释放。新窗口接纳时应用最新动态/历史差分，保留重叠占据及正确最近障碍索引。

候选必须覆盖当前位置每边 25 米，且历史 clear_revision 不落后。位置突跳或撤销水位失配就丢弃候选重试；旧窗口也不足时不推进观测时间、版本或心跳，等待合格窗口。纯历史晋升不阻塞换窗。

`/sdf_map` 与 `/esdf_map` 使用 reliable、transient_local、depth 1 的完整快照。地图工作窗与显示范围不同；搜索边界检查由规划器负责，map_bridge 不重置目标或轨迹。

100 米窗口为 1000×1000 格；单份 float SDF 约 3.8 MiB，核心数组约 82 MiB，重建期间会持有多份地图。关闭 rolling 的 600 米备用图扩大到 36 倍格数，不能沿用默认负载结论。JPS 按实际访问分配方向状态，缓存不足时继续原计算，不改变搜索规则。

test_rolling_map 覆盖限频、覆盖、世界坐标一致、准备期间障碍增删、拒绝后重试及线程退出。完整 CPU、DDS 和传感器负载仍需在部署环境测量。
