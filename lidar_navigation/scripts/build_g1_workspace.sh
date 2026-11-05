#!/usr/bin/env bash
# 在 G1 的 Foxy 环境构建当前工作区，限制并发以控制内存占用。
set -eo pipefail
workspace_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
source /opt/ros/foxy/setup.bash
cd "$workspace_dir"
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
export MAKEFLAGS=${MAKEFLAGS:--j2}
# Keep installed launch/config files linked to this workspace source.
colcon build --symlink-install --base-paths src --executor parallel --parallel-workers 2 \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON "$@"
