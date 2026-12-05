共享 RealSense 录制

  bash run_record.sh
  bash run_record.sh --seconds 30 --output /path/to/recordings

按 Ctrl+C 会关闭相机录制并写入会话状态。等待终端输出 Saved 后再复制会话目录。
只要其他采集者仍需要共享相机，录制结束后相机服务会继续运行。

会话内的 verify_recording.py 可读取 bag 并对照帧索引。
