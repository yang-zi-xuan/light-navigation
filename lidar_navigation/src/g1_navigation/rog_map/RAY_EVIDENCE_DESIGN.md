# ROG 射线证据

`/rog_map/ray_evidence` 为 PointCloud2，map 系，保留真实扫描源时间，best effort/volatile/depth 1。每条消息对应一份已处理扫描，不补造被覆盖的输入。

| 字段 | offset | 类型 |
| --- | ---: | --- |
| x/y/z | 0/4/8 | FLOAT32，map 米制格中心 |
| evidence | 12 | UINT8：1 hit，0 known-free |

little-endian，point_step=16、height=1、row_step=width×16，其余字节补零。格中心遵循 ORIGIN_AT_CENTER，用 round(world/resolution) 量化，不能改用 floor；当前分辨率 0.1 米。

hit 必须是有效真实端点。free 必须被当前真实射线穿过且概率低于 p_free；端点、同扫描近 hit 后方、FOV 外、无照射、地图滑出和时间遗忘都不产生 free。同格 hit 优先，命中掩码即使超出输出上限也继续抑制误 free。

默认只在有订阅者时生成，最多 10 Hz、每帧 40000 hit 与 20000 free，总数不超过 60000；超额安全省略，单帧数据最多 960000 字节。源时间保持 ROS 采样时间，限频使用单调时钟。

并行射线用原子计数与线程私有首次触及列表，合并后更新概率。计数、掩码和输出缓冲按局部格数/每帧上限有界，不随行程或历史帧数增长。

静态历史由 map_bridge 消费并逐 XYZ 晋升/撤销，见 [历史规则](../map_bridge/STATIC_HISTORY_DESIGN.md)。test_ray_evidence 覆盖真实源时间、限频、遮挡、容量、重叠射线、两种概率更新路径及非法参数。
