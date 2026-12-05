# G1 只读机体反馈

```bash
bash spatial_memory/build.sh
bash spatial_memory/run_body.sh
```

包名保留为 `g1_spatial_memory`。它提供 `g1_body_model` 和原生关节样本读取库。输出见[关节与手指反馈](src/g1_spatial_memory/BODY_MODEL.md)。本目录保存机器人模型许可与文件清单。

DFQ 指尖反馈需要在本地环境中明确启用并指定空闲串口。参考 [环境配置示例](config/hands.env.example)，读取操作只查询位置寄存器。
