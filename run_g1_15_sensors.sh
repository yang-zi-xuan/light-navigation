#!/usr/bin/env bash
set -eo pipefail
G1_WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
config="${G1_SENSOR_CONFIG:-$G1_WS/zixuan.yang-dev/sensor_hub/config/sensors_g1_15.yaml}"
depth_mode=auto
inspect_launch=0
launch_args=()
for argument in "$@"; do
    case "$argument" in
        --no-depth|--require-depth)
            if [[ "$depth_mode" != auto && "$depth_mode" != "$argument" ]]; then
                echo "--no-depth 与 --require-depth 不能同时使用。" >&2
                exit 2
            fi
            depth_mode="$argument"
            ;;
        config:=*) config="${argument#config:=}" ;;
        -h|--help|-s|--show-args|--show-arguments|--print-description)
            inspect_launch=1
            launch_args+=("$argument")
            if [[ "$argument" == -h || "$argument" == --help ]]; then
                echo "D435 默认复用共享采集或尝试空闲设备，设备忙时继续其他采集。"
                echo "--no-depth 跳过 D435；--require-depth 要求取得 D435 并允许厂家服务交接。"
            fi
            ;;
        *) launch_args+=("$argument") ;;
    esac
done
# The ROS launcher changes directory after validating the profile.
if [[ -n "$config" && "$config" != /* ]]; then
    config="$PWD/$config"
fi

source "$G1_WS/operations/cpu_scheduler/enroll.sh"
astra_cpu_enroll phone
export ASTRA_CPU_SCHEDULER="$G1_WS/operations/cpu_scheduler/scheduler.py"
source "$G1_WS/hiking_deploy_g1/setup_g1_foxy.sh"
if (( ! inspect_launch )); then
    profile_tool="$G1_WS/operations/g1_sensor_recorder/d435_collection_config.py"
    uses_depth=$(python "$profile_tool" --uses-d435 "$config")
    if [[ "$uses_depth" == yes && "$depth_mode" != --no-depth ]]; then
        acquire_args=(acquire --owner "g1-15-sensors-$$" --pid "$$"
            --config "$G1_WS/hiking_deploy_g1/instinct_onboard/configs/g1_four_policies.yaml")
        if [[ "$depth_mode" == auto ]]; then
            acquire_args+=(--if-free)
        fi
        if python "$G1_WS/operations/g1_sensor_recorder/camera_control.py" "${acquire_args[@]}"; then
            echo "D435 已接入共享采集。" >&2
        else
            status=$?
            if [[ "$depth_mode" != auto || "$status" != 75 ]]; then
                exit "$status"
            fi
            echo "D435 正被占用，本次跳过深度、彩色和相机 IMU，继续启动其余采集。" >&2
            depth_mode=--no-depth
        fi
    elif [[ "$depth_mode" == --require-depth ]]; then
        echo "所选配置未启用 D435，无法使用 --require-depth。" >&2
        exit 2
    fi
    if [[ "$depth_mode" == --no-depth && "$uses_depth" == yes ]]; then
        config=$(python "$profile_tool" "$config" "$G1_WS/.runtime/sensor-configs")
        echo "本次采集使用无 D435 配置 $config" >&2
    fi
fi
# exec retains the camera owner PID for the life of this collection, when acquired.
export SENSOR_HUB_SKIP_UNITREE_SETUP=1
exec bash "$G1_WS/zixuan.yang-dev/sensor_hub/scripts/start_sensor_hub.sh" \
    config:="$config" "${launch_args[@]}"
