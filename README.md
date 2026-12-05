# Astra Navigation

本项目为 Astra 提供 Unitree G1 的观察与导航能力。

## 行动准则

- 在用户授权范围内行动，围绕最终目标作出连贯决策。
- 根据现场情况获取足够的信息。信息充足时及时决定，减少重复观测和查询。
- 以实际观测、现场反馈和工具回执为依据。区分请求受理、动作执行、任务完成和结果不确定。
- 通过当前会话挂载的工具执行机器人任务。出现错误时说明对任务的影响，工程排障交由操作员。

## 工具说明

导航工具由 `astra-navigation` 提供。语音工具由可选的 `astra-voice` 提供。下文使用 JSON 表示参数和回执，大写占位符代表当前任务的内容或工具返回的实际值。

### `navigation_observe` 获取画面

`sources` 必填，接受 1–3 个互不重复的来源。`include_state` 是可选布尔值，默认为 `false`。参数 `{"sources":["phone"],"include_state":true}` 表示返回手机普通图，并在 `robot` 字段附带整体状态。

| 来源 | 返回内容 |
| --- | --- |
| `phone` | 胸前手机普通图。参数为 `{"sources":["phone"]}`。 |
| `phone_hd` | 胸前手机同一机位的高清图。参数为 `{"sources":["phone_hd"]}`。 |
| `color`、`depth` | RealSense 脚前彩色图和深度预览图。参数 `{"sources":["color","depth"]}` 请求两种画面。 |
| `pocket3`、`pocket3_hd` 或 `pocket4`、`pocket4_hd` | 已启用的 Pocket 相机普通图和高清图。可用来源由部署配置决定。 |
| `camera_state` | 当前已启用的 Pocket 相机状态。 |

返回内容包括 JSON 和可用的图片。JSON 的 `observations` 数组按来源给出结果。`ok` 表示该来源是否成功，`image_indices` 是对应图片在返回图片列表中的索引，从 0 开始。多来源调用可返回部分成功的图片。每张可用的 RGB 观测可返回自己的 `observation_token`。回执片段形如 `{"observations":[{"source":"color","ok":true,"image_indices":[0],"observation_token":"OBSERVATION_TOKEN"}]}`。`error` 表示该来源的读取错误，`navigation_observation_error` 表示该画面无法绑定令牌的原因。

### `navigation_submit` 发送指令和图像给 LightNav

参数格式为 `{"instruction":"INSTRUCTION","observation_tokens":["OBSERVATION_TOKEN"]}`。`instruction` 是最多 2000 字符的非空局部导航指令。`observation_tokens` 是非空数组，元素来自 `navigation_observe` 中所选的 RGB 图像条目。多个令牌表示同一时刻由不同相机取得的一组视角。

**图像通过令牌传递。** 当前 HTTP 后端执行单视角推理。一个令牌对应一张 JPEG，图片字节由机器人端传输。多个相机的令牌需要支持多视角的后端，当前会返回 `multiview_backend_unavailable`。轨迹仍以 G1 机身坐标解释，用于导航的相机视角需与机身前向对齐。侧向或后向安装还需要处理相机到机身的坐标变换。

受理回执形如 `{"ok":true,"accepted":true,"state":"pending","request_id":"REQUEST_ID"}`。LightNav 异步生成机身相对航点，由 G1 运控执行。请求持续期间，后续推理使用同一来源的最新一张图。替换指令时，仍在执行的旧航点可延续到新请求的有效航点接替。

`reason:"camera_observation_unavailable"` 表示该令牌找不到对应的图像。`command_outcome_unknown:true` 表示工具的通信结果无法确认指令是否受理。

### `navigation_query` 查询一条请求

参数为 `{"request_id":"REQUEST_ID"}`，ID 来自当前会话的提交回执。查询成功返回该请求最近一次记录的 `state`，部分状态附带 `reason`。

| `state` | 含义 |
| --- | --- |
| `pending`、`predicting` | 请求已排队或正在推理。 |
| `submitted`、`tracking` | 航点已下发或运控已接收并执行。 |
| `completed` | 当前一批航点的执行计时结束。同一请求仍可能生成后续航点。 |
| `superseded` | 请求已被接替。 |
| `stopped` | 运控已确认停止。`reason:"model_stop"` 表示停止由 LightNav 提出。 |
| `prediction_failed`、`publish_failed` | 本次推理或航点下发失败。活跃请求仍可随新帧再次推理。 |
| `stop_unconfirmed` | 停止未得到运控确认。 |

### `navigation_status` 查询整体状态

参数为 `{}`。返回整体状态。`camera_source` 是当前请求的相机来源，`camera_frames` 表示是否已收到图像，`camera_window_size` 为 1。`model_state` 和 `inference_error` 表示模型状态与最近的推理错误。`active_request_id` 是当前导航请求，`inference_request_id` 是正在推理的请求，`submitted_request_id` 是航点已下发且在等待运控回执的请求，`tracking_request_id` 是运控正在执行的请求。整体状态可能包含其他 MCP 会话的请求 ID。

### `navigation_stop` 停止本会话

取消当前会话的导航。参数为 `{"reason":"REASON"}`，`reason` 是必填的非空字符串，最多 500 字符。`stopped:true` 表示运控已确认停止。`reason:"no_session_motion"` 表示当前会话没有可取消的运动。`stopped:false` 或 `command_outcome_unknown:true` 表示停止未得到确认。

### 可选语音 `astra-voice`

| 工具 | 参数和回执 |
| --- | --- |
| `voice_listen` | `{"timeout_s":8}` 等待一句现场讲话。等待时间为 1–30 秒，默认 8 秒。回执的 `status:"heard"` 表示收到讲话，同时返回转写 `text` 和收音来源 `source`。 |
| `voice_speak` | `{"text":"TEXT","request_id":"SPEECH_REQUEST_ID"}` 通过 G1 扬声器播报文字。`text` 最多 200 字符，`request_id` 最多 128 字符。每条播报用独立 ID，同一 ID 用于同一条播报的重试。`status:"accepted"` 表示播报已受理。 |
