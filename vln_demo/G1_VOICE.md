# G1 语音工具

在 G1 上单独启动语音服务，保持终端打开。Codex 在项目中重新连接后会加载 `g1_voice`。

```bash
bash /home/unitree/astra-navigation/vln_demo/run_g1_voice.sh service
```

内置麦克风无有效音频时，可以接 USB 麦克风。用 `arecord -l` 查看其 ALSA 卡名和设备号，然后在启动命令前加 `G1_VOICE_USB_DEVICE='plughw:CARD=实际卡名,DEV=0'`（设备号以命令输出为准）。

- `robot_listen({"timeout_s":8})` 等待下一句完整话，返回 `text` 和实际麦克风来源。看到 `audio_unavailable` 时检查内置音频流或 USB 设置。
- `robot_speak({"text":"导航已暂停","request_id":"voice-001"})` 让 G1 用自己的扬声器播报。每次新播报使用新 ID，重试沿用原 ID。`accepted` 表示音频服务已受理。

其它支持 stdio 的客户端使用命令 `bash /home/unitree/astra-navigation/vln_demo/run_g1_voice.sh mcp`。中文识别在 G1 本地完成。服务只在 `robot_listen` 调用期间读取音频。

## 安装与重新构建

在项目根目录执行。构建使用项目已有的 Codex Python、Unitree SDK2 和系统中的 `nlohmann/json.hpp`。如果 JSON 头文件在自定义位置，向 CMake 传入包含 `nlohmann` 子目录的 `-DJSON_INCLUDE=/path/to/include`。将[语音模型压缩包](https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/sherpa-onnx-streaming-zipformer-zh-14M-2023-02-23.tar.bz2)保存为 `/tmp/g1-zh14m.tar.bz2`。

```bash
runtime="$PWD/.runtime/g1-voice"
install -d -m 700 "$runtime"
mkdir -p "$runtime/model"
printf '%s\n' '2cbd71b640d9c37d3784f29367333a4577b0398b62e9deeed418170b081cba8b  /tmp/g1-zh14m.tar.bz2' | sha256sum -c - && \
  tar -xjf /tmp/g1-zh14m.tar.bz2 --strip-components=1 -C "$runtime/model"
vln_demo/.venv-codex/bin/python -m venv "$runtime/venv"
"$runtime/venv/bin/python" -m pip install --only-binary=:all: sherpa-onnx==1.12.33
cmake -S vln_demo/g1_voice -B "$runtime/build" -DCMAKE_BUILD_TYPE=Release \
  -DUNITREE_SDK2_ROOT="$PWD/.runtime/third_party/unitree_sdk2"
cmake --build "$runtime/build" -j2
```

这两个工具每次只处理一句。接实时语音模型时，连续音频使用单独的双向连接，模型的动作调用继续通过机器人 MCP。
