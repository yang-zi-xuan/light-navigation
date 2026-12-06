#!/usr/bin/env bash
# 在 G1 的 Foxy 环境构建当前工作区，限制并发以控制内存占用。
set -eo pipefail
workspace_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
source /opt/ros/foxy/setup.bash
if [[ -n "${G1_DDS_SETUP:-}" ]]; then source "$G1_DDS_SETUP"; fi
interfaces_overlay="${G1_ROBOT_INTERFACES_SETUP:-$workspace_dir/../robot_interfaces_ws/install/local_setup.bash}"
source "$interfaces_overlay"
cd "$workspace_dir"
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
export MAKEFLAGS=${MAKEFLAGS:--j2}

sdk_root=${UNITREE_SDK2_ROOT:-"$workspace_dir/../.runtime/third_party/unitree_sdk2"}
if [[ -z "${UNITREE_SDK2_ROOT:-}" && ! -d "$sdk_root/include" ]]; then
  sdk_root="$HOME/astra-navigation/.runtime/third_party/unitree_sdk2"
fi
dds_root=${G1_DDS_ROOT:-"$HOME/cyclonedds_ws/install/cyclonedds"}
dds_include=${DDS_INCLUDE_DIR:-"$dds_root/include"}
dds_library=${DDS_LIBRARY:-"$dds_root/lib/libddsc.so"}
native_options=()
[[ ! -d "$sdk_root/include" ]] || native_options+=("-DUNITREE_SDK2_ROOT=$sdk_root")
[[ ! -f "$dds_include/dds/dds.h" ]] || native_options+=("-DDDS_INCLUDE_DIR=$dds_include")
[[ ! -f "$dds_library" ]] || native_options+=("-DDDS_LIBRARY=$dds_library")

# Keep installed launch/config files linked to this workspace source.
colcon build --symlink-install --base-paths src --executor parallel --parallel-workers 2 \
    --packages-up-to g1_navigation_bringup \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON "${native_options[@]}" "$@"
