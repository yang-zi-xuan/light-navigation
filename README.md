# Astra Navigation

Astra 用胸前相机观察并拆分任务，LightNav 根据连续八帧图像输出十个机身相对航点，G1 的开环执行器把它们交给自研运控。

每段平移的目标速度为 1.2 m/s，持续时间等于该段距离除以 1.2。机器人按时长执行，`robot_query` 的完成回执表示发令计时结束。Astra 可重新观察画面确认实际位置。

- [日常启动命令](使用说明.md)
- [部署与操作手册](WORKSPACE_STARTUP.md)
- [导航工具与准则](vln_demo/CODEX.md)
- [参考资料与索引](shared_knowledge/README.md)
- [开发约定](VERSIONING.md)
