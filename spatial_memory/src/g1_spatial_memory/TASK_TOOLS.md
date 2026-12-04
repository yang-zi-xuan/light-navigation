# G1 任务空间工具

任务 AI 可以从完整点云图选择目标，用自己的名称同时保存多个位置，并查询它们相对机器人、掌根或其他位置的坐标。15 号 G1 默认在本机按需渲染图片和查询标记。地图、关节和新扫描均来自机器人。本机任务文件保存在 `~/.local/share/g1-spatial-tasks`，Windows 工作站可选。

## 启动与日常检查

在 15 号 G1 的 `~/astra-navigation` 中沿用原有定位导航入口。雷达启动时会准备机体状态、历史点池、场景桥和本机查询服务。机端复用已有 LIO 逐帧注册回波。用 `bash robot_stack.sh status` 查看进程，用 `bash robot_stack.sh logs` 查看含 `astra-spatial-query` 的日志。

本机查询监听 `http://127.0.0.1:9231/health`，可在 G1 独立查询地图和标记。使用 Windows 服务时，在对应工作区运行 `py -3.13 scripts/spatial_task_stack.py start --host g1-15-wired`，用 `py -3.13 scripts/spatial_task_stack.py status` 检查监督与 SSH 转发。工作站健康地址为 `http://127.0.0.1:9228/health`。

项目 MCP 名称为 `g1_spatial_memory`，独立 stdio 命令为 `bash ~/astra-navigation/robot_stack.sh spatial-mcp`。已有客户端重新连接后读取更新的工具定义。`bash robot_stack.sh spatial-status` 检查当前任务端点。MCP 每次调用都会核验服务实例。`ready` 表示完整几何和定位可用。`observation_frames` 统计有效的新扫描，满点池时 `geometry_version` 仍会随几何更新推进。

退出雷达终端会保留空间记忆与本机查询服务。用 `bash robot_stack.sh spatial-query-stop` 单独停止本机查询，用 `bash robot_stack.sh spatial-query-start` 恢复。机端 `bash robot_stack.sh stop` 会结束该栈拥有的查询服务、其他空间服务和内存点池。工作站 `stop` 仅结束其监督创建的进程与隧道。原工作站标记继续保存在 `.local_data/spatial_tasks/marks.json`，与 G1 本机标记独立保存，切换服务不会自动迁移。地图会话改变后，原会话的标记会报告不可用。

## 五个任务工具

`get_spatial_view` 主图默认按虚拟相机的光轴深度着色。近处为黄橙色，中间为红紫色，远处为蓝色。深色背景表示缺测，机体保留模型材质色。主图有完整空白角落时显示渐变色标和两端的米数，`color_key.legend_box` 给出它的像素框。所有视图的深度配色都可读取 `depth_scale_m`。默认按可见环境点像素深度的第 2 和第 98 百分位选取色域，向外取整并至少覆盖 0.3 米，超出色域的值使用端点颜色。跨帧比较时可以固定 `depth_range_m=[0.3,1.5]`。原有高度配色可用 `color_by="height"` 选择。像素回查和 16 位毫米图始终使用真实命中深度。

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

因时手食指可用下面的模型末端做几何估计，左右手分别选择 `L_index_intermediate` 和 `R_index_intermediate`。模型从对应原厂 Link16 网格取远端 Y 极值处顶点的中点，距指节原点约 45.5 mm。实物指腹标定后，改用该指腹在连杆系中的 `offset_m`。每次查询在 `site` 与 `offset_m` 中选一项。

```json
{"task":"door","expected_session":"7","names":["接触处"],"frame":"body/pelvis","body_time_basis":"live_arm_held_shape","contact_point":{"link":"L_index_intermediate","site":"model_tip"}}
```

`contact_point.point_basis` 与每个 `from_contact.point_basis` 标出实际参考点。`model_fingertip` 使用网格末端，`link_origin` 使用连杆原点，`link_offset` 使用调用方指定的非零偏移。`from_contact.target_mode` 和 `target_quality` 保留标记类型与质量。粗略面板参考点到指节原点的距离只适合预接近；要读出按键表面间隙，还需定位对应按键及其朝向。

`contact_point.position_m` 给出该点在输出系中的位置。`link_pose.xyz` 和 `link_pose.quat_xyzw` 给出同一输出系中的连杆原点及朝向。有独立测得的指腹三维坐标时，可用这个位姿将指腹变换回连杆系，检验局部偏移。指骨查询的 `contact_point.observation.hand_shape` 随源数据保留六轴顺序、原始读数、来源和映射方法。`position_basis` 记录指骨位置所用的运动学依据。

持续跟踪时把示例中的 `"7"` 换成建标回执返回的 `session` 字符串。指定 `contact_point` 的同一次查询还会给出标记和指端各自的 `map_position_m`，以及两者之差 `from_contact.map_delta_m`。顶层 `map_frame` 是本次地图坐标系的实际名称。机器人转身或平移后，继续在该地图系比较历次误差，再取当次 `frame="body/pelvis"` 的 `delta_m` 给手臂规划。地图会话暂时缺失时，固定会话的查询返回 `map_session_unavailable`。如果换图则返回 `map_session_changed`，即使新图已有同名标记也要先确认目标。

标记的 `map_state` 和 `map_quality` 描述该点在地图中的来源和质量。例如固定按键被手遮挡，腕臂反馈一时中断，仍可读到原世界坐标。此时等待新的腕臂观测再使用 `from_contact`。若 `map_state=needs_view`，需要重观测并确认几何对应关系。若只是暂时遮挡且世界标记仍有效、手臂反馈已更新，就继续按相应目标点的剩余位移接近。预接近点和按钮表面分开命名，抵达预接近点后切换到表面目标。模型指腹已到预期位置而实物效果未出现时，根据新反馈在可信的几何上重新选点，更新同名标记后继续跟踪，并用独立的按键状态或接触反馈确认结果。

要根据本次测量规划一段直线平移，可在查询内指定 `tracking_step`。如下例，调用方已确认到板前接近点有 12 厘米连续净空，用 5 毫米作为该预接近点的到位容差。

```json
{"task":"door","expected_session":"7","names":["接近处","接触处"],"frame":"body/pelvis","body_time_basis":"live_arm_held_shape","contact_point":{"link":"L_index_intermediate","site":"model_tip"},"tracking_step":{"name":"接近处","max_step_m":0.12,"tolerance_m":0.005}}
```

`tracking_step.status=advance` 给出骨盆系 `translation_m`，方向从所选指端指向所选标记，长度为实际余量与 `max_step_m` 中的较小者。`within_tolerance` 表示指端到本阶段标记的几何距离已进入容差。到达板前点后，下一次查询选择具体接触处。关节样本重复、倒退、换代，或坐标、腕臂、目标依据不足时，返回 `unavailable` 及 `reason`。换代后先核实当前腕臂与目标状态，再建立新采样基准。此查询适用于 `fixed`、`surface` 及其派生点。净空与接触效果由现场反馈判断。

SONIC 站定接近时，用 `robot_arm_move.spatial_target` 传入以上同一任务、地图会话、标记名、接触点、步长上限和容差。运控入口重新读取空间快照，按同一快照的虚拟掌点和指端余量生成绝对掌目标，避免旧余量叠加到已移动的手掌。只读预看同样的目标时，在 `tracking_step` 中加 `"sonic_side":"left"` 或 `"right"`。原动作跟踪期间用 `robot_query` 等待；下一段把上次动作回执中的 `tracking_step.sample` 原样传入 `spatial_target.after_sample`。若刚改变手形，先在 `contact_point.observation.hand_shape` 核对六轴读数与新手形一致，将该次 `hand_sample_ns` 作为 `min_hand_sample_ns` 传给下一次 `tracking_step` 或 `spatial_target`。保持同一手形时可以复用该手形的实测值。

每个可解析标记的 `from_contact.delta_m` 等于标记坐标减去所选点坐标，`distance_m` 是两点间距。有单位法向的标记还返回法向有符号投影 `normal_component_m` 和切向距离 `tangent_distance_m`。输出坐标系中的三个轴上，`normal_delta_m` 与 `tangent_delta_m` 相加为原始向量。法向朝向自由空间时，指腹位于板前对应负投影。派生接近点的分量以该派生点为原点。未给法向的按键标记只返回原始向量和距离。

手形与腕部朝向保持时，可用这个向量判断手掌还需向哪个方向平移。姿态变化后重新查询。向量结果的 `target_state`、`target_quality` 保留标记的观测状态和质量。`held` 反映坐标换算是否用了留存的连杆观测。`contact_point.observation` 给出关节及适用的手指采样时刻。连续查询时，可用已有的 `feedback_epoch`、`joint_tick` 识别是否读到同一帧关节反馈，手指另看 `hand_sample_ns`。连杆暂缺时，`contact_point.reason` 给出原因，已有标记照常返回。接触结果由现场反馈确认。

`surface` 使用重复观测修正可约束的分量，`fixed` 保存任务指定的世界位置，`relative` 随父标记变化。`attached` 需要指定 `parent_frame` 和 `attachment_confirmed=true`，用于已确认随该连杆运动的物体。`rigid` 的成员使用同一 `group`，需要重新确认同名位置的对应关系才能更新整体位姿。设置时可在 `get_spatial_marks` 开启 `diagnostics` 查看支持条件。

遮挡后，`remembered` 表示位置依赖历史观测，`needs_view` 表示需要新视角确认目标，`unavailable` 表示缺少有效坐标关系。关节或手指反馈过期时，相应连杆查询返回不可用状态。距离、角度和重复性受定位、标定及表面可观测方向约束。

## 网络与资源

默认本机查询直接读取 G1 回环端口 18765 的场景桥。选用工作站服务时，监督通过本地 18765 转发至机器人的场景桥，并从机器人的回环端口 9228 至 9230 中选择空闲端口反向转发至工作站查询服务。机端 9231 专供 G1 本机查询。两条连接均使用显式选择的同一 SSH 别名。查询服务在图像请求间复用缓存，数值深度、像素到 XYZ 和机体遮挡在同一次渲染产生。图片视图缓存有字节和有效期上限。地图标记按会话保存，任务选择不需要记忆点槽编号。

旧工具 `get_scene_overview` 的文本点数由 `limit` 控制。指定 `front_view=true` 时，其图片使用同一完整渲染服务的基座前视和原始环境点。查询服务或地图不可用时，查询返回原因。需要当前胸部姿态和手部遮挡时使用 `get_spatial_view` 的 `chest`。

## 手部时间基准

`get_spatial_marks` 默认使用 `body_time_basis=live`。实时机体变换要求关节样本年龄在 350 ms 内。若桥明确保留了同一地图会话内最近一次实测姿态，默认读查询还可使用年龄不超过 24 小时的关节和手形留存值。地图系换算另需当前可用的地图姿态或 10 s 内的同会话位姿缓存。结果中的 `position_m` 表示相对该实测连杆姿态的位置；标记与向量会给出 `held=true`、`fresh=false` 和 `remembered` 或 `needs_view`。在 `retained_links` 可查机体姿态、关节时间与年龄，手指另有自己的采样时间和年龄。手腕与手指的测量时刻可以不同。留存坐标用于任务记忆与复查，创建或附着标记时仍要求有效的新变换。

要回答扫描发生时目标相对掌根在哪里，可指定 `body_time_basis=scan_aligned`，接受最大年龄 650 ms 的严格时间配对。返回的 `frame_observation` 包含地图位姿、机体位姿和关节时间以及关节样本年龄。地图会话变化或超过有效期时查询返回不可用。请求胸高视图时，服务会等待同一地图会话中可用于叠加的躯干姿态。以 `scan_aligned` 查询机体连杆或接触点时，服务会在同一快照中检查输出坐标系与所选接触点连杆，手指还要满足手形的配对条件。两类请求的重试窗口均为 1.2 秒。

工作站暂时收不到场景目录时，从最后一次有效回复的原采样年龄继续计时。机体回复驻留总时长超过 0.8 s，或单手测量年龄超过 500 ms，各自转为留存。桥请求超时后，默认读查询只使用最近已确认地图会话的历史姿态，`frame_observation.map_fresh=false`。关节与手形的有效期各自从实测时刻计算。读取缓存不会延长这两个期限和独立的 10 s 地图位姿期限。已观测到会话变化时立即结束旧会话的留存。

指腹对准固定标记时，`body_time_basis=live_arm_held_shape` 要求同会话地图姿态与当前手臂关节配对，关节年龄上限为 350 ms，关节、机体位姿和地图位姿的时间差上限为 100 ms。查询使用该帧掌根姿态、实测六轴手形和对应 URDF 重新计算指骨，再变换调用方提供的指腹偏移。手形最多保留 24 小时。若手指在两次编码器读取之间运动，模型点随手形测量更新。手臂陈旧或手形失效时返回具体原因，该标记不输出 `from_contact`。

`contact_point.observation.arm_fresh` 表示腕臂通过实时条件，`hand_shape_held` 表示本次计算复用了手形，`hand_sample_ns`、`hand_age_ms` 和 `joint_tick` 可用于分别检查两者的更新。`from_contact.delta_m` 为目标减指腹模型点；有法向时，`normal_component_m` 为有符号法向分量，`tangent_delta_m` 为输出坐标系中的切向误差向量。物理接触与实物指腹的绝对偏差仍需独立测量。
