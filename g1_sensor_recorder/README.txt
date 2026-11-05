原始传感器录制

仅在需要保存原始相机/雷达数据时由操作员运行；导航任务不要求开启录制。

在机器人上录制60秒：
  cd /home/unitree/astra-navigation/g1_sensor_recorder
  ./record_standalone.sh --seconds 60

只订阅已有雷达数据：
  ./run_record.sh --livox-only

默认保存到本目录 recordings/，可用 --output 指定目录。
完整录制会复用或启动共享相机采集，不发送运动指令；不要与另一套独占相机的程序同时启动。
手动停止用 Ctrl+C，等待 Saved 后再复制整个会话目录。

每个会话自带 README.md、verify_recording.py、实际配置和时间索引。
读取格式、时间戳和单位以该会话说明为准；原始数据保留在 RealSense bag 与 Livox ROS bag 中。
