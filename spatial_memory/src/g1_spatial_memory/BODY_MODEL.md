# G1 关节与手指反馈

`g1_body_model` 从 Unitree `LowState` 读取 29 个关节角，并在 `/spatial_memory/body` 发布骨盆坐标系下的连杆位姿、简化显示几何及测得的手形。输出为 `std_msgs/msg/String` 中的 JSON。节点只读取关节及手指状态。

`joint_ns` 是主机接收时间，`joint_tick` 是设备计数。关节样本超过 350 ms 时标记为 `held_joints`。发布者切换或计时器回退会清除旧样本，`feedback_epoch` 随之更新。检查 `status`、`fresh` 和 `joint_age_ms` 判断数据是否可用于当前观测。

手形使用左右手各自的六轴反馈，经掌根的关节几何推算手指连杆。有可用测量时，`hands` 提供手形、采样时间和来源。位置为模型估计。默认关闭串口读取。

使用明确确认的空闲串口时，设置 `G1_DFQ_LEFT_PORT` 或 `G1_DFQ_RIGHT_PORT`，并设置 `G1_DFQ_READ_IDLE_SERIAL=1` 后启动 `bash spatial_memory/run_body.sh`。参考仓库 `spatial_memory/config/hands.env.example`。ROS 参数 `dfq_left_port`、`dfq_right_port`、`dfq_read_idle_serial` 可覆盖环境变量。节点每次持有字符设备号文件锁和串口独占标志，仅发送一个 FC03 实测位置查询，随后释放串口。设备锁和独占标志无法检测所有已经打开串口的程序。若有其他驱动使用该串口，请让它独占设备。
