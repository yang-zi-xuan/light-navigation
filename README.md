# Astra Navigation

本项目给 Astra 提供 Unitree G1 的观察、导航和停止工具。通过当前会话的 MCP 服务 `astra-navigation` 调用。下文的 JSON 是工具参数，`OBSERVATION_TOKEN` 和 `REQUEST_ID` 要换成这次运行中实际返回的值。

## 行动准则

- 机器人任务只通过当前会话的 MCP 工具进行。根据图像和回执行动。源码、配置、服务启停和故障排查交给操作员。
- 用户明确要求移动时才提交导航。围绕最终目标，选一段画面能够支持的连贯行动，写清可见地标、移动方向或停点。
- 先看胸前普通图。信息足够就立即决策。只有缺少当前判断所需的信息时，才进一步看高清图、辅助画面或状态。
- 用户要求停止时，立即调用 `navigation_stop`，根据回执报告结果。确认到达以新画面或现场反馈为准。
- 报错时说明回执和它对任务的影响。发令结果未确认时，先用状态和已有请求 ID 判断进度，避免重复发令。

## 从观察到到达

以“走到走廊前面的白门”为例。观察、提交、查询和停止在同一个 MCP 会话内进行。

1. **观察。** 调用 `navigation_observe`，参数 `{"sources":["phone"]}`。看返回的图片，在 JSON 的 `observations` 数组中找到 `source:"phone"` 的条目并取出 `observation_token`。若画面可用但没有令牌，等采集补齐后重新观测一次。
2. **拆任务并发给 LightNav。** 若白门和通往门口的走廊在画面里，调用 `navigation_submit`，参数 `{"instruction":"沿前方走廊走到白门门口停下","observation_token":"OBSERVATION_TOKEN"}`。收到 `accepted:true` 后保存 `request_id`，继续看回执。
3. **跟进。** 调用 `navigation_query`，参数 `{"request_id":"REQUEST_ID"}`。推理或执行期间，在要判断进度、调整或确认到达时补看画面。收到 `completed` 或 LightNav 请求停车时，重新观测确认机器人所在位置。
4. **调整或结束。** 原指令仍合适且请求还在进行时，继续跟进原请求。需要换指令时，先取新观测和令牌，再提交并查询新的请求 ID。确认已到达但本会话仍有导航在进行时，调用 `navigation_stop`，参数 `{"reason":"已确认到达白门，结束导航"}`。已到达且导航结束后，向用户汇报。用户要求中途停止时直接调用停止工具。

## 导航工具 `astra-navigation`

### `navigation_observe` 获取画面

`sources` 必填，可选 1–3 个互不重复的来源。`include_state` 默认 `false`。传 `{"sources":["phone"],"include_state":true}` 会附带 `robot` 状态，省去一次单独的状态查询。

| 来源 | 用法 |
| --- | --- |
| `phone` | 胸前手机普通图。用于决定当前怎么走，也只有它能返回导航令牌。 |
| `phone_hd` | 同一机位的高清图，用来分辨文字、小物体或地标。调用 `{"sources":["phone_hd"]}`。 |
| `color`、`depth` | RealSense 脚前彩色图和深度预览。可分别取，也可一起调用 `{"sources":["color","depth"]}`。 |
| `pocket3`、`pocket3_hd` 或 `pocket4`、`pocket4_hd` | 选配的辅助视角。按当前工具允许的来源调用。已启用的 Pocket 相机可用 `camera_state` 读取状态。 |

返回内容包括 JSON 和可用的图片。按 `observations` 各条目的 `source`、`ok` 和 `image_indices` 识别对应图片，索引从 0 开始。手机观测成功时，可从类似 `{"observations":[{"source":"phone","ok":true,"image_indices":[0],"observation_token":"OBSERVATION_TOKEN"}]}` 的回执片段中找到令牌。没有令牌时，读该条目的 `navigation_observation_error` 或 `error`。复查后仍看不到所需画面时，向用户说明缺少什么信息。

### `navigation_submit` 发送指令和图像给 LightNav

`instruction` 和 `observation_token` 都必填。`instruction` 最长 2000 字符，实际用一句可见、具体的指令即可。比如 `{"instruction":"向左转进画面里的敞开门","observation_token":"OBSERVATION_TOKEN"}`。

**图像通过令牌传递。** `navigation_observe` 给 Astra 一张胸前普通图，并在机器人端绑定以这张图结尾的连续八帧。`navigation_submit` 用令牌取出这八张 JPEG，按拍摄时间从旧到新连同指令一起发给 LightNav 0.5。工具参数只有指令和令牌，图片字节由机器人端传输。高清图、RealSense 和 Pocket 画面可以辅助 Astra 决策。LightNav 的八帧来自胸前普通图。

受理回执形如 `{"ok":true,"accepted":true,"state":"pending","request_id":"REQUEST_ID"}`。LightNav 异步返回机身相对航点，由 G1 运控执行。活跃请求会继续使用最新连续八帧更新航点。换指令时，仍在执行的旧航点可继续执行，直到运控接替为新请求的有效航点。需要马上停时调用 `navigation_stop`。

若回执的 `reason` 是 `continuous_camera_observation_unavailable`，重新观察 `phone` 取得新令牌再提交。若返回 `command_outcome_unknown:true`，先查看状态和已有回执。

### `navigation_query` 查询一条请求

调用 `{"request_id":"REQUEST_ID"}`。使用本会话提交返回的 ID。查询成功时根据 `state` 和 `reason` 判断进度。

| `state` | 如何处理 |
| --- | --- |
| `pending`、`predicting` | 已排队或正在推理。等待后续回执。 |
| `submitted`、`tracking` | 航点已下发或运控已接收并执行。需要确认现场时再补观测。 |
| `completed` | 这一批航点执行计时已结束。同一请求仍可能更新航点。看新画面或依据现场反馈确认是否到达。 |
| `superseded` | 此请求已被接替。查询新请求。 |
| `stopped` | 运控已确认停止。`reason:"model_stop"` 表示停车由 LightNav 提出，仍需确认位置。 |
| `prediction_failed`、`publish_failed` | 这次推理或航点下发失败。后续新帧可以继续推理。按状态和回执说明当前影响，避免重复提交相同任务。 |
| `stop_unconfirmed` | 停止没有确认，立即如实告知用户。 |

### `navigation_status` 查询整体状态

调用 `{}`。用 `camera_frames` 和 `camera_window_size` 查看取帧，用 `model_state` 和 `inference_error` 查看推理情况。`active_request_id` 是当前导航请求，`inference_request_id` 是正在推理的请求，`submitted_request_id` 是航点已下发等待运控回执的请求，`tracking_request_id` 是运控正在执行的请求。换任务期间这些 ID 可能不同。整体状态的请求 ID 可能属于其他会话，查询和停止按当前会话处理。

### `navigation_stop` 停止本会话

传入必填的 `reason`，最多 500 字符。例如 `{"reason":"用户要求立即停止"}`。收到 `stopped:true` 后可报告运控已确认停止。`reason:"no_session_motion"` 表示当前会话没有可取消的运动。`stopped:false` 或 `command_outcome_unknown:true` 表示停止未得到确认。

## 可选语音 `astra-voice`

该服务挂载时，可按需收听现场讲话或播报。导航工具可独立使用。

| 工具 | 调用及结果 |
| --- | --- |
| `voice_listen` | `{"timeout_s":8}` 等待一句现场讲话。可传 1–30 秒，省略时为 8 秒。收到 `status:"heard"` 后读取转写 `text` 和收音来源 `source`。 |
| `voice_speak` | `{"text":"导航已停止","request_id":"speech-01"}`。文字最多 200 字符，ID 最多 128 字符。每条新播报使用新 ID，同一条重试沿用原 ID。`status:"accepted"` 表示播报已受理。 |
