# 旧 harness 兼容接口

Codex任务使用[run_codex.sh](CODEX.md)。本文仅供维护兼容入口；工具名和动作时长不能套用到Codex。导航行为统一遵循[四条准则](CODEX.md#导航准则)。

用最少的时间和最少的信息做出快速规划，可以移动就立刻下发移动目标。边移动边决策，雷达规划配合语义约束。

只按照说明调用工具，不检查错误，不进行错误分析，不分析过程构成，不重复调用工具。模型只负责接收信息和发送运动指令，持续完成任务；用现有信息做出抉择，不因信息缺失或工具错误终止任务。不重复相同指令或无变化查询；任务所需的新信息和未知结果原ID回执仍可读取。

- `run_harness.sh "任务"`运行一次任务；无参数进入同进程交互。它需要自己的模型配置。
- `VLN_MOTION_BACKEND=lidar|direct`选择后端，不自动切换、不并行输出。雷达实机输出需独立启用`--actuate`。
- 默认提示由`agent_context/core.md`、`profile.md`和对应`rules/`组成；工具实际返回时附其`tool_notes/`，不增加准备调用。`VLN_PROMPT_DOCS_ENABLED=0`使用`autonomous_prompt.py`后备提示。
- 一次响应选一批信息，或单独一个`step`、`set_lidar_goal`、`answer_user`、`finish_navigation`；信息最多4批，失败也计入。受理动作结束本轮，不再补答。
- direct的`step`使用归一化摇杆，时长1–60秒，截止后进入下一轮。lidar的`set_lidar_goal`是map米制单目标替换，不提供队列；队列用Codex入口。
- lidar受理后机器人可继续执行。`answer_user`/`finish_navigation`只结束推理，不撤销已受理目标；退出不等于停车。用户Ctrl+C或独立stop/pause明确停止。
- 移动中持续接收必要信息；路线不变就保留目标，不验收雷达路径。兼容循环没有只续轮的continue工具；持续只读决策使用Codex，不靠重发目标续轮。

原文、工具结果和图片自动归档到当前任务记忆。按ID用`memory_read`/`memory_read_image`读取，目录仅元数据，旧图不是实时观测。参考图可用`--image`从共享目录导入；`VLN_SHARED_KNOWLEDGE_DIR`配置根目录。原图、模型解读和现场图片分开保留。

实际可用工具由`agent_context/catalog.json`与当前工具表决定。Pocket 3目前禁用；手柄、急停和显式暂停优先。地理路线与定位仅用手机功能，其他规则见[CODEX.md](CODEX.md)。
