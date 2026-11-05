# Android 导航助手

包名 `org.robotworkspace.phonegps`，入口 `.NavigationActivity`。地图、GPS状态与导航共用页面和定位订阅；旧 `.LocationActivity` 仅转发。应用不发布机器人动作。

## 页面与有效性

- 设置高德 Web JSAPI Key 和 securityJsCode；凭据只存私有 `files/amap_web_config.json`。
- 输入 GCJ02 终点或搜索并核对结果，最多 8 个有序途经点；开始导航需精确定位权限及有效 GPS。
- 停止导航、到达、浏览地图或修改目标都保留定位采集。无 GPS 显示 no_fix，保持地图，不切到其他页面。
- 页面固定竖屏、前台常亮；它不是后台定位服务，关闭/锁屏后必须检查快照年龄。
- 原始 GPS 为 WGS84；高德 JSAPI 完成搜索、转换和步行规划。所有分段成功才采纳路线，不伪造定位/路线。
- Android导航有效性要求非模拟 GPS、位置年龄≤15秒、精度≤50米；机器人读取端还会按自己的更严格年龄检查。到达是GPS估计，需现场核实。
- 粗定位是独立参考，最长30秒、最大200米误差。橙色标记与蓝色严格 GPS 分开，不使 `navigable` 变为真。

## 电脑接口

优先使用上级 `read_gps.py`、`read_navigation.py`，参数见[定位与导航](../README.md)。底层 Intent 协议：

| 参数 | 行为 |
| --- | --- |
| `navigation_action=open/start/stop` | 打开页面、开始或停止指引 |
| `navigation_action=gps_stream` | 绑定共享定位输出请求，不改目标/视野 |
| `navigation_action=target_command` | 处理带 request_id 的目标 JSON |
| `navigation_action=view_command` | 处理带 request_id 的 `viewport_json` |
| `route_action=load/delete/import` | 按 route_request_id 管理历史 |
| `coarse_action=reload` | 重载私有粗定位配置 |

目标使用 `destination_longitude/latitude/name`、可选 `session_id` 和途经点；完整请求校验由读取脚本和 Activity 实现。未知结果先读取原请求回执，不重复发送新请求。

`gps_stream` 附 `request_id`、`provider_mode`、可选 `target_accuracy_m`。自动 ROS 始终使用 gps；显式 network/auto 复用已有粗定位，不另开订阅或擅自打开开关。GPS流只发布≤5秒、非模拟且数值有效的fix；network最多30秒，保留真实provider。

## 私有数据

| 路径 | 内容 |
| --- | --- |
| `files/location.json` | GPS流状态、原始定位与采集心跳 |
| `files/navigation.json` | 版本1导航快照、seq、目标、WGS84/GCJ02、指引、粗定位 |
| `files/amap_web_config.json` | 高德私有配置 |
| `files/coarse_location_config.json` | 粗定位开关及质量阈值 |
| `files/routes/`、`files/route_index.json` | 完整路线与索引，最多100条 |
| `files/route_action_result.json` | 历史操作回执 |

JSON采用同目录临时文件+同步+rename；缺失值为 null。定位每秒更新 `stream_active`、`updated_elapsed_realtime_ms`、`updated_at_unix_ms`。与手机 `/proc/uptime` 比较心跳可判断是否更新，GPS无fix本身不能判为断连。

历史load仅预览；import仅读固定 `files/route_import.json`（最多8MiB），其 `_import_request_id` 须匹配 Intent。完整路线不含Key；无效导入不改变当前导航。更新APK前保存需要保留的目标和路线。

## 地图截图与视野

API26+通过PixelCopy导出可见地图或完整导航内容区，最多每2秒一次，图片与其导航快照原子关联。API23–25返回 `map_capture_unsupported`。不截设置页或其他应用，不用新状态包装旧图。

视野参数：`zoom` 为0.125–8（默认1，对应高德级别16）；东/北偏移各为±50000米。原点使用本次有效GCJ02位置，GPS优先、粗定位其次；偏移不累加，无定位不使用默认浏览中心。普通导航刷新保留视野，手动操作/页面重建使旧视图回执失效。

`map_viewport` 记录 request_id、actual_zoom、anchor_source、origin、center、bounds。图片 `ok/fresh` 与路线 `navigation_ok/navigable` 独立；地理范围和截图像素不能当雷达目标坐标。

## 构建与更新签名

需要JDK、API26+ `android.jar`、aapt、dalvik-exchange或dx、zip、zipalign、apksigner、keytool。可设置 `JAVA_HOME`、`ANDROID_SDK_ROOT`、`ANDROID_JAR`、`DALVIK_EXCHANGE`。

```bash
PHONE_GPS_KEYSTORE=/已有签名/debug.keystore ./build.sh
adb install -r build/phone-gps-helper.apk
```

必须沿用已安装应用的签名，并核对证书；`PHONE_GPS_KEYSTORE` 优先于 `AMAP_SIGNING_KEYSTORE`。显式key不存在时构建失败；未指定且本地 `build/debug.keystore` 不存在时才新建。构建产物/密钥不提交。不要卸载应用或清数据解决签名不匹配，以免丢失配置与历史。持续 GPS 恢复不自动构建/安装APK。
