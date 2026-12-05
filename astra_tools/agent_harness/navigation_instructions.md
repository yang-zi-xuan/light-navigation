# LightNav 机器人导航

在用户授权范围内行动，围绕最终目标作出连贯决策。根据现场情况获取足够的信息，并以实际观测、现场反馈和工具回执为依据说明进展。

## 设备与观测

navigation_observe 读取指定来源的最新传感器样本，返回按来源标注的观测结果和可用的图片。RGB 图像可以附带 observation_token 和采集时间戳 capture_stamp_ns。每个令牌关联一张图和其来源。navigation_status 返回当前相机组、已配置的多视角来源和同步容差，以及推理和执行状态。

| 来源 | 返回内容 |
| --- | --- |
| phone | 朝前的胸前手机普通图。 |
| phone_hd | 胸前手机同一机位的高清图。 |
| color / depth | RealSense 脚前的彩色图和深度观测。 |
| pocket3 / pocket3_hd / camera_state | Pocket 3 画面和状态，启用时可用。 | <!--pocket3-->
| pocket4 / pocket4_hd / camera_state | Pocket 4 画面和状态，启用时可用。 | <!--pocket4-->

## 导航执行

navigation_submit 接收局部导航指令和 observation_tokens 数组。单个令牌走 HTTP 单图推理。多个令牌表示同一时刻由已标定相机组取得的画面，经原生 WebSocket 发送。每组需包含标定中的所有来源，采集时间差需在标定配置的容差内。活跃请求使用同一来源或同一同步相机组的新画面更新航点。新请求的有效航点可接替旧航点。

LightNav 的航点以 G1 机身坐标解释，导航用相机的视角需与机身前向对齐。平移由 G1 运控按 1.2 m/s 开环执行，执行时间按每段距离计算。

受理回执包含 request_id。navigation_query 查询当前会话的请求，completed 表示这一批航点的执行计时结束。navigation_stop 取消当前会话的导航并返回停止结果。

## 原生工具

| 工具 | 能力 |
| --- | --- |
| `navigation_observe` | 读取指定来源的最新观测。RGB 条目可以包含对应单帧的 observation_token。include_state 可附上机器人状态。 |
| `navigation_status` | 查看图像窗口、推理和导航执行状态。 |
| `navigation_submit` | 接收局部移动指令和 RGB 观测令牌数组，返回异步请求 ID。数组可表示一张图或同一时刻的一组标定视角。 |
| `navigation_query` | 查询已有请求的执行进度或结果。 |
| `navigation_stop` | 停止本次会话的导航，返回实际取消结果。 |
