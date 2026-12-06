# G1 语音工具

在 G1 的项目根目录安装语音配置并启动服务。把示例中的 `old-g1` 换成当前机器人对应的部署配置。Astra 在项目中重新连接后会加载 `astra-voice`。

```bash
./astra install --profile old-g1 --with-voice
./astra voice start
```

可用 `arecord -l` 查看 USB 麦克风的 ALSA 卡名和设备号。在 `~/.config/astra/voice.env` 设置 `G1_VOICE_USB_DEVICE='plughw:CARD=实际卡名,DEV=0'`，设备号以命令输出为准。

- `voice_listen({"timeout_s":8})` 等待下一句完整话，返回 `text` 和实际麦克风来源。看到 `audio_unavailable` 时检查内置音频流或 USB 设置。
- `voice_speak({"text":"导航已暂停","request_id":"voice-001"})` 让 G1 用自己的扬声器播报。每次新播报使用新 ID，重试沿用原 ID。`accepted` 表示音频服务已受理。

其它支持 stdio 的客户端从工作区调用 `./astra mcp voice`。工具听写在 G1 本地完成。豆包通话期间，服务持续读取同一麦克风并分发音频。

## 安装与重新构建

在项目根目录执行。扬声器助手使用 Unitree SDK2 与 Cyclone DDS。安装本地听写时，将[语音模型压缩包](https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/sherpa-onnx-streaming-zipformer-zh-14M-2023-02-23.tar.bz2)保存为 `/tmp/g1-zh14m.tar.bz2`，并将 `ASTRA_MCP_PYTHON` 指向部署使用的 Python 3.11 或更新版本。

```bash
runtime="$PWD/.runtime/g1-voice"
install -d -m 700 "$runtime"
mkdir -p "$runtime/model"
printf '%s\n' '2cbd71b640d9c37d3784f29367333a4577b0398b62e9deeed418170b081cba8b  /tmp/g1-zh14m.tar.bz2' | sha256sum -c - && \
  tar -xjf /tmp/g1-zh14m.tar.bz2 --strip-components=1 -C "$runtime/model"
"${ASTRA_MCP_PYTHON:?设置为部署使用的 Python}" -m venv "$runtime/venv"
"$runtime/venv/bin/python" -m pip install --only-binary=:all: sherpa-onnx==1.12.33
./astra build --profile old-g1 --voice
```

这两个工具每次只处理一句。豆包的连续语音会话使用 `./astra realtime`，复用本地收音与扬声器。仅使用实时通话和播报时可省略本地听写模型，安装听写模型后可调用 `voice_listen`。 [通话配置](../docs/WORKSPACE_STARTUP.md#豆包实时通话与-netnav)
