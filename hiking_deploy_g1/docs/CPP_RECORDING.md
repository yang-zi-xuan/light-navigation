# C++ 运控录制

在部署目录启动：

```bash
./run_d435_cpp.sh --record               # dry-run
./run_d435_cpp.sh --nodryrun --record    # 实机运控
```

`--record` 不带参数，输出到 `recordings/YYYYMMDD_HHMMSS_ffffff/`。Ctrl+C 正常结束并排空写队列；L2/R2急停仍有效。录制随控制器退出结束。

## 保存内容

| 内容 | 说明 |
| --- | --- |
| `config.yaml`、`metadata.yaml` | 本次配置、接口、模式、模型和binding定义 |
| `models/*.engine`、`policy_configs/` | 实际引擎及策略参数快照 |
| `source/` | 控制器、构建、启动、深度流和协议源码 |
| `data_*.bin` | 每控制周期输入、推理输出、命令与时间 |

模型、配置和源码在控制循环前复制。每周期一条记录，冷启动也记录；过渡时两次策略调用放在同一条。网络binding按引擎顺序保存真实float32 host buffer，包括Hiking深度encoder。原始输出、混合关节目标和限幅后发布值分别保存。

D435 debug引擎须包含actions、height_map、velocity；路径含debug但缺输出时启动失败。height_map为512个float32（16×32），velocity为3个float32，保留导出模型单位和顺序。

## 离线读回

```bash
python instinct_onboard/scripts/read_cpp_recording.py recordings/会话目录
python instinct_onboard/scripts/read_cpp_recording.py recordings/会话目录 \
  --policy d435_student --start 500 --count 100 --export-npz /tmp/samples.npz
python instinct_onboard/scripts/read_cpp_recording.py recordings/会话目录 \
  --policy d435_student --compare-onnx /path/to/matching.onnx
python instinct_onboard/scripts/visualize_cpp_recording.py recordings/会话目录
python instinct_onboard/scripts/package_cpp_recording.py recordings/会话目录
```

读取器需要NumPy/PyYAML，比较ONNX另需ONNX Runtime，可视化另需Pillow。以上只读录制并写离线产物，不发布运动。

可视化生成自包含HTML，含时延、动作、本体输入、关节目标、深度历史；`--policy lsio`选择策略，`--image-fps`指定图像采样频率（默认10Hz）。debug高度图按训练约定 `z=-height_map-0.5` 显示，16×32网格间距0.05米、中心x=0.3米；不改原始输出。

打包在录制停止后运行，ZIP包含整个会话及HTML；重复运行会替换对应ZIP。与TensorRT比较时另行保留匹配的ONNX模型。

## 格式与写入边界

`.bin` 段头为 `G1PKT002`（旧版 `G1PKT001`），其后为小端uint32长度及记录payload。按metadata解析周期、Unix/单调时间、状态/深度年龄、策略/阶段、命令、网络binding、推理时间和29关节目标。

v2追加node顺序的 `requested_tau/command_tau/tau_est` 三组29元素float32（N·m）；前两者为限幅前后等效PD+前馈力矩，最后一项为周期起始LowState估计。v1无完整力矩数组，可用匹配的 `torque_clipping.csv` 按命令编号和精确时间补充事件。

后台写线程使用128周期预分配队列，控制线程不做文件IO或等待磁盘；约256MiB分段、约200ms执行fdatasync。存储慢时丢录制周期并报告计数，不阻塞控制；读取器用cycle缺口识别遗漏，遇到未完成尾包返回此前完整记录。断电/强杀可能丢内存或未同步数据。D435全量输入录制约3.5MB/s，长期录制需预留磁盘。
