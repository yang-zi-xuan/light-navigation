# G1 任务空间工具

任务 AI 可以从完整点云图选择目标，用自己的名称同时保存多个位置，并查询它们相对机器人、掌根或其他位置的坐标。下文命令用于 15 号 G1 和有线连接的 Windows 工作站。图片由工作站按需计算，地图、关节和新扫描来自机器人。任务文件默认保存在启动命令所在工作区的 `.local_data/spatial_tasks/marks.json`。

## 启动与日常检查

在 15 号 G1 的 `~/astra-navigation` 中沿用原有定位导航入口。执行 `bash robot_stack.sh start` 时，机体状态、历史点池和场景桥默认随定位启动。用 `bash robot_stack.sh status` 查看进程。机端复用已有 LIO 逐帧注册回波。

已部署的 Windows 工作站在当前用户登录后启动轻量监督。连到 15 号机且场景桥就绪后，监督建立回环 SSH 转发并启动图片与标记服务。可在工作区运行 `py -3.13 scripts/spatial_task_stack.py status`。工作站须保持在线才能查询完整图片与命名位置，机器人可独立积累历史点云。

项目 MCP 名称为 `g1_spatial_memory`，独立 stdio 命令为 `bash ~/astra-navigation/robot_stack.sh spatial-mcp`。已有客户端重新连接后读取更新的工具定义。工作站健康地址为 `http://127.0.0.1:9228/health`。机器人的远端转发在 9228 至 9231 中选择可用的回环端口，`bash robot_stack.sh spatial-status` 自动检查当前端口。MCP 每次调用都会核验服务实例。`ready` 表示完整几何和定位可用。`observation_frames` 统计有效的新扫描，满点池时 `geometry_version` 仍会随几何更新推进。

工作站 `stop` 仅结束该监督创建的进程与隧道，持久化标记保存在 `.local_data/spatial_tasks/marks.json`。机端 `bash robot_stack.sh stop` 会结束该栈拥有的空间服务和内存点池。地图会话改变后，原会话的标记会报告不可用。

## 五个任务工具

| 工具 | AI 可执行的操作 |
| --- | --- |
| `get_spatial_view` | 选择 `overview`、`chest`、`look_at`、`top` 或 `base_forward`。输入当前范围的全部有效点，返回 PNG 和 `view_ref`。`depth=true` 同时返回与彩图同一投影的深度图。`geometry=raw` 查看原始回波，`geometry=refined` 在独立观测验证通过的区域使用修正后的点。 |
| `sample_spatial_view` | 一次查询原图的若干 `[u,v]` 像素。命中时返回地图 XYZ、光轴深度和距离，单位为米。图像左上角为原点。 |
| `set_spatial_marks` | 在同一 `task` 下批量设置名称、位置和更新方式。支持图上像素或带参考系的 XYZ。使用同一 `request_id` 重试同一次写入。 |
| `get_spatial_marks` | 一次读取多个命名位置。支持 `map`、`base`、`body/R_hand_base_link` 等官方连杆。可附 `pairs`，返回每对标记从首项到末项的向量和距离。 |
| `remove_spatial_marks` | 按任务和名称移除标记。存在依赖时默认拒绝。明确指定 `dependents=cascade` 可连同依赖删除，`dependents=freeze` 把可解析的派生位置固定到地图系。 |

### 从图像建立接触点和接近位置

先调用 `get_spatial_view`。以下请求选择胸高视角，显示关节反馈对齐的官方机体，同时返回深度图。

```json
{"task":"door","view":"chest","depth":true}
```

AI 在这张图上辨认接触处，把下例中的引用和像素换成本次图像实际返回的值。可先用 `sample_spatial_view` 检查选到的深度层。`unknown` 表示该像素缺少支持，`body` 表示投影命中机器人，`view_expired` 要求重新取图并在新图上重新选点。要查看手后的历史几何，可在下一张图请求 `environment_only=true`。胸前手机照片用于辨认外观，手机像素与虚拟胸高视图之间没有经过标定的直接米制换算。

默认深度图以颜色表示距离。需要完整数值图时指定 `depth_encoding="millimetres_u16"`，第二张 PNG 是逐像素毫米深度，零代表缺测。精确回查返回米制浮点数。对候选区域先进行检查时可以传 `rect=[left,top,right,bottom]` 和对应 `view_ref`，四边均包含在区域内，结果列出环境、机体、未知像素数和环境深度分布。返回的代表位置来自该图的真实像素命中。

```json
{"task":"door","request_id":"door-marks-1","marks":[
  {"name":"接触处","mode":"surface","view_ref":"替换为该图的引用","pixel":[367,205]},
  {"name":"门框","mode":"fixed","view_ref":"替换为该图的引用","pixel":[511,222]}
]}
```

通过后续回波确认接触处法向后，再添加 `{"name":"接近处","mode":"relative","parent":"接触处","normal_offset_m":0.06}`。正偏移沿返回的单位法向。先在地图视图中检查法向朝向期望的自由空间。机器人移动时可用下例在同一机体快照下查三个位置。

```json
{"task":"door","names":["接触处","接近处","门框"],"frame":"body/R_hand_base_link","pairs":[["接触处","接近处"]]}
```

要在骨盆系中读取从手部某点到目标的平移量，给 `get_spatial_marks` 增加 `contact_point`。例如下面的查询选取右掌根连杆原点。要看指尖或工具尖端，换成实际连杆名，并填写从该连杆原点到所选点的实测偏移。偏移按连杆自身的轴表示，单位为米。

```json
{"task":"door","names":["接触处","接近处"],"frame":"body/pelvis","contact_point":{"link":"R_hand_base_link","offset_m":[0,0,0]}}
```

`contact_point.position_m` 给出该点在输出系中的位置。`link_pose.xyz` 和 `link_pose.quat_xyzw` 给出同一输出系中的连杆原点及朝向。有独立测得的指腹三维坐标时，可用这个位姿将指腹变换回连杆系，检验局部偏移。指骨查询的 `contact_point.observation.hand_shape` 随源数据保留六轴顺序、原始读数、来源和映射方法。`position_basis` 记录指骨位置所用的运动学依据。

每个可解析标记的 `from_contact.delta_m` 等于标记坐标减去所选点坐标，`distance_m` 是两点间距。有单位法向的标记还返回 `normal_component_m` 和 `tangent_distance_m`。前者是 `delta_m` 在该标记法向上的有符号投影，后者是沿切平面的剩余距离。法向朝向自由空间时，指腹位于板前对应负投影。派生接近点的分量以该派生点为原点。未给法向的按键标记只返回原始向量和距离。

手形与腕部朝向保持时，可用这个向量判断手掌还需向哪个方向平移。姿态变化后重新查询。向量结果的 `target_state`、`target_quality` 保留标记的观测状态和质量。`held` 反映坐标换算是否用了留存的连杆观测。`contact_point.observation` 给出关节及适用的手指采样时刻。连续查询时，可用已有的 `feedback_epoch`、`joint_tick` 识别是否读到同一帧关节反馈，手指另看 `hand_sample_ns`。连杆暂缺时，`contact_point.reason` 给出原因，已有标记照常返回。接触结果由现场反馈确认。

`surface` 使用重复观测修正可约束的分量，`fixed` 保存任务指定的世界位置，`relative` 随父标记变化。`attached` 需要指定 `parent_frame` 和 `attachment_confirmed=true`，用于已确认随该连杆运动的物体。`rigid` 的成员使用同一 `group`，需要重新确认同名位置的对应关系才能更新整体位姿。设置时可在 `get_spatial_marks` 开启 `diagnostics` 查看支持条件。

遮挡后，`remembered` 表示位置依赖历史观测，`needs_view` 表示需要新视角确认目标，`unavailable` 表示缺少有效坐标关系。关节或手指反馈过期时，相应连杆查询返回不可用状态。距离、角度和重复性受定位、标定及表面可观测方向约束。

## 网络与资源

工作站通过本地 18765 端口转发至机器人的点云桥。机器人默认从回环端口 9228 至 9231 中选择可用端口，将请求反向转发至工作站任务服务。两条连接均使用显式选择的同一 SSH 别名。工作站完整缓存随图像请求复用，数值深度、像素到 XYZ 和机体遮挡在同一次渲染产生。图片视图缓存有字节和有效期上限。地图标记按会话保存，任务选择不需要记忆点槽编号。

旧工具 `get_scene_overview` 的文本点数由 `limit` 控制。指定 `front_view=true` 时，其图片使用同一完整渲染服务的基座前视和原始环境点。工作站或地图不可用时，查询返回原因。需要当前胸部姿态和手部遮挡时使用 `get_spatial_view` 的 `chest`。

## 手部时间基准

`get_spatial_marks` 默认使用 `body_time_basis=live`。实时机体变换要求关节样本年龄在 350 ms 内。若桥明确保留了同一地图会话内最近一次实测姿态，默认读查询还可使用年龄不超过 24 小时的关节和手形留存值。地图系换算另需当前可用的地图姿态或 10 s 内的同会话位姿缓存。结果中的 `position_m` 表示相对该实测连杆姿态的位置；标记与向量会给出 `held=true`、`fresh=false` 和 `remembered` 或 `needs_view`。在 `retained_links` 可查机体姿态、关节时间与年龄，手指另有自己的采样时间和年龄。手腕与手指的测量时刻可以不同。留存坐标用于任务记忆与复查，创建或附着标记时仍要求有效的新变换。

要回答扫描发生时目标相对掌根在哪里，可指定 `body_time_basis=scan_aligned`，接受最大年龄 650 ms 的严格时间配对。返回的 `frame_observation` 包含地图位姿、机体位姿和关节时间以及关节样本年龄。地图会话变化或超过有效期时查询返回不可用。请求胸高视图时，服务会等待同一地图会话中可用于叠加的躯干姿态。以 `scan_aligned` 查询机体连杆或接触点时，服务会在同一快照中检查输出坐标系与所选接触点连杆，手指还要满足手形的配对条件。两类请求的重试窗口均为 1.2 秒。

指腹对准固定标记时，`body_time_basis=live_arm_held_shape` 要求同会话地图姿态与当前手臂关节配对，关节年龄上限为 350 ms，关节、机体位姿和地图位姿的时间差上限为 100 ms。查询使用该帧掌根姿态、实测六轴手形和对应 URDF 重新计算指骨，再变换调用方提供的指腹偏移。手形最多保留 24 小时。若手指在两次编码器读取之间运动，模型点随手形测量更新。手臂陈旧或手形失效时返回具体原因，该标记不输出 `from_contact`。

`contact_point.observation.arm_fresh` 表示腕臂通过实时条件，`hand_shape_held` 表示本次计算复用了手形，`hand_sample_ns`、`hand_age_ms` 和 `joint_tick` 可用于分别检查两者的更新。`from_contact.delta_m` 为目标减指腹模型点；有法向时，`normal_component_m` 为有符号法向分量，`tangent_delta_m` 为输出坐标系中的切向误差向量。物理接触与实物指腹的绝对偏差仍需独立测量。
