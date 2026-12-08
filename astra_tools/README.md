# 机器人任务接口

Astra、豆包和直连终端向任务管理器提交完整的 instruction，并取得 request_id。豆包导航默认使用 Insta360 全景视频。Astra 和直连终端默认使用胸前手机，也可选 Insta360。同一任务固定使用所选相机的新帧，在同一 WebSocket 模型回合内持续推理。跟踪器按帧时间和部署所选的雷达或机身里程计位姿闭环换轨。导航与手柄共用当前步态的速度上限。实际发令取决于航点间距、航向和剩余距离。

Astra MCP 与 JSON CLI 的五个工具共享同一份[参数说明](agent_harness/navigation_instructions.md)。MCP 入口为 `./astra mcp navigation`，CLI 用 `./astra call --session <名称> navigation_status '{}'` 查询状态。同一 CLI 会话可继续查询或取消已受理的任务。观察请求可独立读取手机、RealSense、Pocket 和 Insta360 图像。Insta360 的单图来源为 `insta360`，视频采集的当前帧来源为 `insta360_video`，两者均为相机坐标系下的 2:1 等距柱状全景。豆包的 `insta360_video(enabled)` 工具控制本次通话上传哪一路画面。

## 使用终端

采集和工具桥启动后，运行 `./astra lightnav`，输入完整任务即可取得请求 ID。无电机输出测试使用 `./astra lightnav --preview`。启动步骤见[使用说明](../使用说明.md)。

| 输入 | 用途 |
| --- | --- |
| 导航指令 | 提交后显示请求 ID，结束时自动显示结果和对应指令。模型请求停车且执行器确认停止后显示“任务已完成”。 |
| `/status` | 查看相机和当前导航状态 |
| `/query [请求ID]` | 查询回执，省略 ID 时查询本会话最近的请求 |
| `/watch [请求ID]` | 跟踪回执的变化，期间可按 `Ctrl+C` 停止会话并退出 |
| `/stop` | 停止本终端会话的导航 |
| `/exit` 或 `Ctrl+C` | 结束会话并在有任务时请求停止，终端报告停止回执 |

`completed` 表示模型给出停车且停止得到确认。跟踪到当前十个航点末端时任务继续等待新轨迹。

## 模型连接

导航桥和独立预览共用部署环境文件的 `LIGHTNAV_WS_URL`。本机 SSH 转发的默认地址是 `ws://127.0.0.1:18050`。直接连接 WSS 网关时，填入完整的 `wss://` 地址；通过 `LIGHTNAV_WS_TOKEN_FILE` 指定 Bearer 令牌文件，通过 `LIGHTNAV_WS_CA_FILE` 指定该网关专用的 CA 或服务器证书。证书须匹配地址中的主机名或 IP。文件路径支持绝对路径、`~` 和 `$HOME`，带空格的路径用引号括起。两个文件设置均可按网关要求省略。

每次提交在独立模型回合内持续返回航点。连接回执包含轨迹长度和航点间隔。ROS Foxy Python 环境的依赖见 [requirements-lightnav.txt](requirements-lightnav.txt)。
