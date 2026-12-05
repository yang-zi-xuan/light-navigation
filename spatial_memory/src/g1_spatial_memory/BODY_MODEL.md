# G1 关节与手指反馈

`g1_body_model` 从 Unitree `LowState` 读取 29 个关节角，并在 `/spatial_memory/body` 发布骨盆坐标系下的连杆位姿、简化显示几何及测得的手形。输出为 `std_msgs/msg/String` 中的 JSON。节点只读取关节及手指状态。

`joint_ns` 是主机接收时间，`joint_tick` 是设备计数。关节样本超过 350 ms 时标记为 `held_joints`。发布者切换或计时器回退会清除旧样本，`feedback_epoch` 随之更新。检查 `status`、`fresh` 和 `joint_age_ms` 判断数据是否可用于当前观测。

手形使用左右手各自的六轴反馈，经掌根的关节几何推算手指连杆。有可用测量时，`hands` 提供手形、采样时间和来源。位置仅为模型估计。无测量时节点报告不可用，不生成手指反馈。默认先读取已有 DFQ broker。#15 的串口配置见 `../../config/hands.sh`。
