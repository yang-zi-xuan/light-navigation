# 固定世界轴里程计

`/g1/odometry/gravity_aligned` 发布 `nav_msgs/msg/Odometry`，frame 为 `map`，child 为 `g1_world_base`；同时间戳发布对应 TF。QoS 为 best effort、volatile、depth 5。

map 的 +Z 向上，X/Y 在定位初始化后固定，不保证地理北向；启动位置默认零，Z 是相对启动高度。重启定位重建坐标系。

| 字段 | 含义 |
| --- | --- |
| header.stamp | 本轮状态的源采样 ROS 时间 |
| position | 机体参考点在 map 中的 XYZ，米 |
| orientation | 固定 [0,0,0,1]，仅描述虚拟固定轴 |
| twist.linear | 世界轴 XYZ 线速度，m/s |
| twist.angular | 固定 [0,0,0] |
| covariance | 位置/线速度及固定姿态/角速度先验 |

真实机体姿态、角速度应读取 `/Odometry_to_base_link`（child 为 g1_base_link），不能使用此固定轴姿态。

有有效点面约束的扫描才发布里程计与 TF；整帧失配通过 `/point_lio_enhance/lio_info` 的 tracking_valid 和匹配计数记录。数据新鲜度仍看源时间与接收时间。

```bash
ros2 topic echo /g1/odometry/gravity_aligned nav_msgs/msg/Odometry \
  --qos-reliability best_effort --qos-durability volatile
```

启动见 [融合入口](../ASTRA_FUSION.md)，实现见 `point_lio_enhance/output_utils.h`、`ros_output.cpp`。
