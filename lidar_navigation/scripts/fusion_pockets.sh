# Shared setup for cameras launched inside the radar process tree.
prepare_fusion_pockets() {
  local camera config sensor_root sensor_setup
  pocket_arguments=()
  if (( ${#pockets[@]} )); then
    export G1_FUSION_POCKET_ROOT="$ROOT"
    sensor_root="$ROOT/../zixuan.yang-dev"
    sensor_setup="$sensor_root/install/local_setup.bash"
    pocket_guard="$sensor_root/sensor_hub/scripts/collection_process_guard.py"
    [[ -f "$sensor_setup" && -f "$pocket_guard" ]] || {
      echo "Pocket 采集需要先构建本仓库的 sensor_hub 工作区。" >&2; exit 1; }
    set +u
    source "$sensor_setup"
    set -u
    for camera in "${pockets[@]}"; do
      case "$camera" in
        pocket3) config=sensors_pocket3.yaml ;;
        pocket4) config=sensors_phone_pocket4.yaml ;;
      esac
      config="$sensor_root/sensor_hub/config/$config"
      python3 - "$camera" "$sensor_root/install" "$config" <<'PY'
from pathlib import Path
import os
import sys
from ament_index_python.packages import get_package_prefix
from sensor_hub.config import active_streams, load_yaml

camera, install, config = sys.argv[1:]
for package in ("sensor_hub", "sensor_hub_msgs"):
    prefix = Path(get_package_prefix(package))
    if prefix.resolve() != (Path(install) / package).resolve():
        raise SystemExit("Pocket 采集包来自其他工作区: " + str(prefix))
executable = Path(install) / "sensor_hub/lib/sensor_hub" / (camera + "_node")
if not executable.is_file() or not os.access(executable, os.X_OK):
    raise SystemExit("缺少 Pocket 采集可执行文件: " + camera)
if not any(stream.startswith(camera + "_image") for stream in active_streams(load_yaml(config))):
    raise SystemExit("没有启用的 Pocket 图像流: " + camera)
PY
      pocket_arguments+=("${camera}_config:=$config")
    done
  fi
}

lock_fusion_pockets() {
  local collection_locks
  if (( ${#pockets[@]} )); then
    collection_locks="${XDG_RUNTIME_DIR:-/tmp}/sensor-hub-${UID}"
    mkdir -p -m 700 -- "$collection_locks"
    exec 19>"$collection_locks/start-${ROS_DOMAIN_ID}.lock"
    flock -w 30 19 || { echo "同一 ROS domain 的采集正在切换，本次未启动。" >&2; exit 73; }
    /usr/bin/python3 "$pocket_guard" --domain "$ROS_DOMAIN_ID" --check-fusion "$ROOT" "${pockets[@]}"
  fi
}
