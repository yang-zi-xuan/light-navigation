# 对话自动归档

后台程序直接读取本工作区的 Codex 和 Claude Code 会话文件，不调用模型、不发出提示词、不接管终端，也不启动机器人。客户端把新消息写入会话文件后，程序通常在两秒内更新 Markdown。

每个对话独立保存，目录使用**对话开始的北京时间**命名。例如：

```text
.runtime/conversation_logs/
└── 2026-11-06_00-09-04.998000_codex/
    ├── 对话记录.md
    ├── images/
    ├── 公开事件.jsonl
    ├── 用量与额度.json
    └── session.json
```

平时只需打开 `对话记录.md`。同一个对话的用户消息、公开思考说明、Claude thinking、答复、工具名和显式公开理由按顺序放在同一文件，图片显示在对应调用位置。继续原会话会更新原目录；不同客户端、不同会话不会混在一起。同一时间启动的会话会自动增加区分后缀。

工具调用以中文用途、工具名和可识别的关键参数展示，例如“观察周围环境（`navigation_observe`）”。对于 `exec` 包装的调用，静态读取脚本中的 `tools.工具名(...)` 或 `tools["工具名"](...)`，展示可确认的工具及字面量参数，不运行脚本；不能静态识别的调用会明确标注。调用标识折叠到“调用信息（用于追溯）”中，返回图片也会注明对应工具。同批返回涉及多个工具时，不猜测每张图片的具体来源。这里只摘录白名单参数及显式 `reason`，不复制整段脚本、终端命令或任意参数。

升级后会自动从仍可读取的原始会话中补全旧工具记录，保留原有消息顺序和图片路径；原始会话已不可用时，只使用已有记录中的工具名，不猜测缺失信息。`公开事件.jsonl` 的 `tool` 字段保存调用标识、入口和可识别工具，便于与 Markdown 对照。

新归档图片使用 `北京时间_序号_SHA256.扩展名` 命名，例如 `2026-11-08_18-25-46.206407_000001_<SHA256>.jpg`，在文件管理器或 IDE 中按名称升序即可按时间查看。时间取自图片所属的会话记录，不是相机拍摄时间；同一时刻的不同图片按归档顺序排列。重复图片沿用首次归档的文件名，缺少有效记录时间时使用 `undated_序号_SHA256.扩展名`，排在有时间的图片之后。已有的纯哈希文件名保持不变，原 Markdown 和公开事件链接继续有效。

Markdown 采用原子替换更新，内容随记录增加；重启或重复读取不会重复追加。记录器通过本地索引保留文件读取位置及事件标识，不需要模型决定何时保存、合并或生成总结。关闭并重新打开已有对话、会话文件截断或重建时仍按同一会话 ID 去重。默认不导入子代理继承的历史，避免把主对话重复复制。

## 记录范围

- **Codex**：公开的 commentary、答复、用户文字、工具名和显式 `reason`，以及工具实际返回和用户提供的图片。不会导出 `reasoning`、私有 `analysis`、加密内容或系统/开发者提示。导航与 LightNav 的运行记录见[导航任务日志](../../astra_tools/README.md#导航任务日志)。
- **Claude Code**：当前项目会话文件里的可读取 `thinking`、用户文字、答复、工具名和显式理由、图片。跳过 `redacted_thinking`、签名、API 请求副本及系统消息。客户端没有写入的内容无法补录。
- **图片**：解码会话中的原始图片块，或复制工具返回的本工作区存档原图；以 SHA-256 去重，同一图片的不同调用仍各自有记录。保留原图字节、哈希和调用标识；不抓新截图、不下载远程图片、不根据文字猜测文件路径。图片丢失、格式不支持或超限时明确标记。支持 PNG、JPEG、WebP、GIF，单图上限 24 MiB、单条原始记录上限 32 MiB。
- **额度和用量**：`用量与额度.json` 保存客户端实际提供的 token 计数、额度窗口和重置时间快照。它不是实时账号查询；快照带原始观测时间。Claude 会话没有提供的额度保持 `null`，不能用 token 数推算订阅余额。

会话日志可能在一个消息或 thinking 块完成后才落盘，因此这里不是逐 token 的屏幕抓取。Claude 官方也说明 transcript 的落盘可能晚于当前消息；参见 [Claude Code hooks](https://code.claude.com/docs/en/hooks)。Codex 的公开事件及用量格式可参考 [Codex non-interactive mode](https://developers.openai.com/codex/noninteractive/)，本程序采用本机客户端已有会话文件，不启动新的 Codex 运行。

日志只保存在本机，目录和索引仅当前用户可访问，不加入 Git。只扫描当前工作区对应的 Claude 项目目录和 `cwd` 匹配的 Codex 主对话。支持 `CLAUDE_CONFIG_DIR`、`CODEX_HOME`，也可通过 `--claude-home`、`--codex-home` 指定来源。不会修改原始会话文件。

## 启动与检查

安装并启动当前用户的后台服务，无需 sudo：

```bash
cd /home/unitree/astra-navigation
python3 operations/conversation_archive/service.py install
python3 operations/conversation_archive/archive.py status
```

安装后仍正常使用 `codex`、VS Code Codex 或 `claude`。用户级 systemd 启动时会自动启动归档服务；是否在无人登录时运行取决于机器的 user lingering 设置。服务本身不调用这两个客户端。首次运行会补录当前工作区已有会话，其后增量处理；原有记录不删除。

如果已安装服务仍指向旧目录，执行上面的安装命令更新启动路径。归档仍保存在仓库根目录的 `.runtime/conversation_logs/`。

查看后台日志、停止或取消自动启动：

```bash
journalctl --user -u astra-conversation-archive.service -n 40
python3 operations/conversation_archive/service.py stop
python3 operations/conversation_archive/service.py disable
```

未启动后台时可手动同步一次。后台已运行时会拒绝第二个写入进程：

```bash
python3 operations/conversation_archive/archive.py sync
python3 operations/conversation_archive/archive.py quota
```

`status` 返回进程身份和状态新鲜度、归档会话数、最近扫描错误；`model_calls` 固定为 0，因为归档器没有模型调用路径。原始文件损坏的记录会在 Markdown 标记缺口，其他可解析内容继续记录。磁盘故障导致退出时，systemd 会重启服务；已落盘的读取位置和未完成渲染状态支持恢复。当前版本不自动删除旧会话，需操作员按磁盘空间管理存档。

## 验证

```bash
python3 -m unittest discover -s operations/conversation_archive -p 'test_*.py'
```

测试使用合成会话和小图，验证续聊去重、公开内容过滤、图像字节一致性、未写完的记录、文件重建、崩溃恢复和权限，不调用模型或真实账号接口。
