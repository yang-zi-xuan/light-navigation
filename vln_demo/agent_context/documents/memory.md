# 任务记忆

原文、图片、工具结果和回执自动归档，不另调工具保存。目录仅元数据；默认含当前任务计数/轮次、最近20条记录、上一轮新增提示和最近两轮最终结果。

- memory_overview：刷新目录。
- memory_list：按类型/轮次/来源/图片筛选编号；limit=1–100，latest_only只取最新总结。
- memory_read：按record_id读原文，offset/limit按字符，单页≤16000；next_offset表示后页。
- memory_read_image：按image_id读原图与来源，不自动展开总结。
- observe_phone_history：按cycle取该轮已保存普通手机图，不保证每轮都有。

已知ID直接读，不重复查目录。读取计信息批次，自动归档与已选图片复用不计。参考图、模型解读和现场图分别保留；旧图/导入图不当当前观测，原时间不刷新。
