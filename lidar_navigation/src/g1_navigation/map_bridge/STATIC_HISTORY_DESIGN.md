# 世界 XYZ 历史障碍

默认开启，每次进程启动为空；只保存确认的世界 XYZ 支持，不保存点云帧或写地图文件。确认上限 1000 万，候选和 free 计时表各 20 万；满时拒新，不淘汰既有确认。

## 证据

输入 `/rog_map/ray_evidence`，协议见 [ROG 射线接口](../rog_map/RAY_EVIDENCE_DESIGN.md)。按 round(world/0.1) 量化，同帧去重、hit 优先。

生产 YAML 晋升门槛：至少 9 个独立 hit 扫描，跨度至少 2.5 秒；撤销门槛：同一 XYZ 至少 12 个连续 free 扫描，跨度至少 3 秒，相邻 free 不超过 0.5 秒。未传生产配置时核心默认分别为 20 次/5 秒、8 次/2 秒。

缺观测不重置 hit；未确认候选 30 秒无 hit 后渐进回收。真实 free 删除候选，hit 重置同 XYZ 的撤销累计。已确认支持无 TTL，不因容量、遮挡、离窗或时间删除；其他高度的 free 不能清整列。静止人车也可晋升，本机制无语义分类。

新候选仅累计采集时新鲜机体高度带内的 hit，保留实际 XYZ。投影后不再按当前 bodyZ 筛选；同 XY 的跨楼层历史可能重叠。所有真实 hit 仍压过同帧 free，避免高度过滤制造负证据。

## 处理与输出

确认存储为单份有序 XYZ set，按 XY 窗口查询并局部去重。独立 history 线程消费有界最新帧槽，最多 1 Hz 提交局部不可变投影；被覆盖帧只降低证据速度，不形成 free。动态 ROG/SDF 保持原 5 Hz。

同 bbox 和 confirmed revision 未变时复用投影；当前 bodyZ 不影响缓存身份。滚动候选需匹配 bbox 并覆盖最新 clear_revision，防止已撤销障碍在换窗时复活。回调不执行全世界投影或持有全局 set 长锁。

`/static_history_obstacles` 只发活动窗口 XY 列，显示 z=0.2，reliable/transient_local/depth 1，最多 1 Hz；空帧同样发布。`/dynamic_obstacles` 保持纯当前投影。`/g1/static_history/status` 报告确认/候选/free 数、活动列、晋升撤销、容量拒绝、丢帧和 revision。

非法布局、超限、旧/非法源时间与过期证据整帧拒绝。退出按顺序结束 rolling/history 线程后释放存储。测试入口为 test_static_obstacle_history 与 test_history_fusion；非默认容量和窗口需重新核算资源。
