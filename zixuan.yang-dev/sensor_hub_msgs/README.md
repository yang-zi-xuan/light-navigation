# sensor_hub_msgs

ROS 2 Foxy 缓冲查询、生命周期与 Pocket 3 接口包；传感器数据仍使用标准 `sensor_msgs`、`nav_msgs`、`diagnostic_msgs`。

从本检出目录的 `zixuan.yang-dev` 构建：

```bash
bash sensor_hub/scripts/build_sensor_hub.sh
source install/local_setup.bash
ros2 interface show sensor_hub_msgs/msg/BufferedSample
ros2 interface show sensor_hub_msgs/srv/GetBuffer
```

| 定义 | 用途 |
| --- | --- |
| [BufferedSample.msg](msg/BufferedSample.msg) | stream/topic/type、源与接收时间、序号、有效性、年龄及CDR字节 |
| [GetBuffer.srv](srv/GetBuffer.srv) | latest、last_n、range、nearest查询及时间/数量限制 |
| [SystemCommand.msg](msg/SystemCommand.msg) | request_id、START=1/OBSERVE=2/STOP=3、流选择与年龄限制 |
| [SystemObservation.msg](msg/SystemObservation.msg) | 独立样本数组、缺失和过期流 |
| [Pocket3State.msg](msg/Pocket3State.msg) | 设备原生云台反馈与有效标志 |
| [SetPocket3Control.srv](srv/SetPocket3Control.srv) | 单项绝对控制及反馈 |

`serialized_data` 是对应 `message_type` 的 ROS CDR，不是JSON或图片文件。查询无匹配可返回空样本；服务成功不代表数据有效。高带宽图像宜直接订阅，具体topic与客户端见 [INTERFACE.md](../sensor_hub/INTERFACE.md)。Pocket 3 模型工具当前禁用。
