# 手机定位与导航

手机 `NavigationActivity` 同时显示地图、发布 GPS 和提供高德步行导航。电脑通过 ADB 读取私有 JSON；ROS/Codex 消费这些数据，不由手机控制机器人。

## 定位

`location.json` 每秒更新 `stream_active`、手机单调时钟心跳与定位状态。有效 GPS 保留 WGS84 原坐标、provider、精度和采样时间；GPS 缺失或超过 5 秒返回 `no_fix`。新心跳不刷新旧定位年龄，连续无 fix 不重开页面或抢占地图。仅采集停止/心跳失联才恢复，持续恢复不构建或安装 APK。

ROS `phone_gps_node` 固定只接受 GPS，发布 `/sensors/phone/gps/fix` 与 `/sensors/phone/gps/status`。无定位时为 `STATUS_NO_FIX`、NaN 坐标、零定位时间戳，缓冲 `valid=false`。

独立读取从 `zixuan.yang-dev` 运行：

```bash
python3 phone_gps/read_gps.py --source gps --timeout 90 --json
python3 phone_gps/read_gps.py --source network --timeout 30 --json
python3 phone_gps/read_gps.py --cached --json
```

`gps` 只返回卫星定位；`network` 读取同页已启用的网络粗定位；`auto` 优先 GPS，其次网络，不开启粗定位开关。保留来源、年龄、`is_fresh`、`is_mock` 和 `target_accuracy_met`。`--accuracy` 指定目标精度，`--serial` 指定设备；`--watch` 是重复单次请求，不是 ROS 持续监听。

ROS 持续流运行时优先读其话题，不并发创建另一主动请求 ID。Python 持续入口为 `start_location_stream`、`read_location_stream_result`；一次性入口为 `read_location`。单次请求可准备/安装助手，更新须遵守[签名约定](android-helper/README.md#构建与更新签名)。

## 地图与路线

手机设置一组高德 **Web JSAPI Key + securityJsCode**，用于底图、搜索、WGS84→GCJ02 转换和步行规划。配置保存在手机私有文件，不编译进 APK、不放入参数、回执或 Git。模板为 `amap_config.example.json`。

```bash
python3 phone_gps/read_navigation.py --web-key-file /私有路径/amap-web.json --action open
python3 phone_gps/read_navigation.py
python3 phone_gps/read_navigation.py --map
python3 phone_gps/read_navigation.py --screen
```

普通读取不安装、启动或停止应用。主动 `--action open|start|stop` 才改变手机页面/导航；目标使用可靠来源的 GCJ02 坐标，支持最多 8 个有序途经点。Codex 入口及请求格式以 [CODEX.md](../../vln_demo/CODEX.md) 为准。

| Codex 来源 | 内容 |
| --- | --- |
| `route` | 路线文字、距离、状态 JSON |
| `route_map` | 可见地图 PNG，长边最多 960 像素 |
| `route_screen` | 完整导航内容区 PNG，长边最多 1920 像素 |

截图需 Android API26+、地图已加载且页面可见；手机最多每 2 秒导出一次。图片 `ok/fresh` 与指引 `navigation_ok/navigable` 分开判断：地图能看不代表 GPS 或步行指引有效。过期、缺图、页面不可见各自报告，不返回旧图。

`set_phone_navigation_target` 下发目标；`set_phone_navigation_view` 调整缩放/地理偏移。后者以本次有效 GCJ02 位置为原点，GPS优先、粗定位其次，不累加上次偏移；没有有效位置不拿浏览中心代替。回执未知时读取原请求结果，不换 ID 重发。

原始 GPS 为 WGS84，手机路线/地图为 GCJ02；都不能直接当作雷达 map 米制坐标。手机地理方向不是机身朝向，步行 ETA 不是机器人动作时长。导航任务可结合手机功能、联网搜索、网页抓取及外部地图接口获取地理信息；实时定位以实际观测为准，坐标须核验来源。

## 粗定位与历史

粗定位独立于严格 GPS 指引：最多接受 30 秒年龄、200 米报告误差，始终 `reference_only=true`、`navigable=false`。橙色“约”标记及误差圈表示参考位置，不能判定精确到达。目标距离不足误差的 3 倍时不提供可靠方位。配置模板为 `coarse_location_config.example.json`。

```bash
python3 phone_gps/read_navigation.py --coarse-read
python3 phone_gps/read_navigation.py --coarse-enabled off
python3 phone_gps/read_navigation.py --list-routes
python3 phone_gps/read_navigation.py --load-route 路线ID
python3 phone_gps/read_navigation.py --export-route 路线ID --output route-backup.json
python3 phone_gps/read_navigation.py --import-route route-backup.json --name 路线名称
python3 phone_gps/read_navigation.py --delete-route 路线ID
```

完整规划成功后才保存路线，最多 100 条。加载只进入 idle 预览，再次开始时用新鲜当前位置重算；导入/删除以匹配请求回执为准。卸载或清除应用数据会删除私有配置与历史，更新不能采用这种方式。

## 运行边界

保持导航应用在前台；页面常亮不等于 Android 后台定位服务。锁屏、切换应用或被系统结束后不保证持续更新，不能仅凭文件存在判断在线。地图无 GPS、定位流停止、ADB 断开和页面不可见必须区分。

ROS导航 JSON 在 `/sensors/phone/navigation`，状态在 `/sensors/phone/navigation/status`。GPS录制用 `record_data --streams phone_gps`；`gps_birdseye_map.py` 仅用于离线录制轨迹查看，不作为导航任务的地理来源。完整手机实现与构建见 [Android 助手](android-helper/README.md)。
