# 机器人任务接口

Astra 的导航工具使用已配置的相机和 LightNav。G1 按模型预测的机身相对路点开环执行。目标方向在当前航向左右 45° 内时直接斜走，超出范围时先转向再走。平移合速度为 1.2 m/s。设备的启动与运行方式见[仓库启动指南](../docs/WORKSPACE_STARTUP.md)。

导航 MCP 提供[导航说明](agent_harness/navigation_instructions.md)和当前工具定义。navigation_submit 接收局部导航指令及所选 RGB 图像的令牌数组。单图走 HTTP，同一时刻的标定相机组走原生 WebSocket。navigation_status 返回相机组、推理和执行状态。navigation_query 的 completed 表示一批航点的执行计时结束。navigation_stop 取消本会话的导航。

JSON CLI 与 MCP 使用相同的五个工具。连续调用时使用同一个 session，以便查询或取消该会话的请求。单次 CLI 调用退出后，已提交的导航仍由桥接进程执行。

在仓库根目录执行 `bash astra call --session <名称> navigation_status '{}'` 可查询执行状态。支持 stdio 的客户端使用 `bash astra mcp navigation` 加载 `astra-navigation`。

## 直接使用 LightNav

相机和工具桥启动后，在仓库根目录执行 `./astra lightnav`。终端默认使用 `phone`，例如 `./astra lightnav --source color` 可选择 RealSense 彩色图。每次推理向 LightNav 提交选定相机的一张图和指令。现场完成运控启动后，由现有执行器执行航点。新模型结果可接替正在执行的轨迹。

| 输入 | 用途 |
| --- | --- |
| 导航指令 | 提交任务并显示请求 ID |
| `/status` | 查看相机和当前导航状态 |
| `/query [请求ID]` | 查询回执，省略 ID 时查询本会话最近的请求 |
| `/watch [请求ID]` | 跟踪回执的变化，期间可按 `Ctrl+C` 停止会话并退出 |
| `/stop` | 停止本终端会话的导航 |
| `/exit` 或 `Ctrl+C` | 结束会话并在有任务时请求停止，终端报告停止回执 |

`completed` 表示一批航点的执行计时结束。可用 `/status` 查看任务是否仍活跃，也可观察实际位置。

## LightNav 服务配置

用户服务读取安装时指定的 LightNav 环境文件（默认 `~/.config/astra/lightnav.env`）。[环境配置示例](config/lightnav.env.example)包含单图 HTTP 和可选多视角 WebSocket 参数。

### 多视角配置

多视角使用 [LightNav 官方 WebSocket 协议](https://github.com/lightorigins/LightNav-0.5/blob/main/docs/PROTOCOL.md)。相机组使用[官方支持的环形布局](https://github.com/lightorigins/LightNav-0.5/blob/main/docs/CAMERAS.md#multi-view-rigs)、相同规格的针孔相机和共同时间基准。标定文件按相机顺序列出已接入的 RGB 来源和对应角度。相机来源及几何数值见[格式示例](config/lightnav.multiview.example.json)，实机使用实际测得的参数。`max_sync_skew_ms` 是组内最大采集时差，默认 50 ms。

在 G1 项目根目录安装可选客户端依赖。

```bash
ros_python=$(PYTHONPATH="$PWD/deployment" /usr/bin/python3 -c 'from configuration import read_deployment; print(read_deployment().ros_python)')
"$ros_python" -m pip install --target "$PWD/.runtime/lightnav-multiview-python" -r astra_tools/requirements-multiview.txt
```

在已安装的 LightNav 环境文件中设置 `LIGHTNAV_MULTIVIEW_URL` 和 `LIGHTNAV_MULTIVIEW_RIG_FILE`，路径中有空格时用引号包起来。独立 SSH 转发使用本机 `ws://127.0.0.1:18050/`，转发目标由 PRO6000 SSH 授权。直连远程服务器时使用 `wss://`，按服务需要配置独立的 CA 和密钥文件。标定文件就绪后，在导航空闲时重启 `astra-navigation-bridge.service` 加载配置。
