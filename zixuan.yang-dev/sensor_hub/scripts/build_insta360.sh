#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../../.." && pwd)"
sdk="${INSTA360_SDK_ROOT:-$HOME/.local/share/astra-navigation/insta360-sdk/2.2.4}"
if [[ ! -f "$sdk/lib/libCameraSDK.so" ]]; then
    echo "Install the supplied Jetson CameraSDK 2.2.4 in $sdk or set INSTA360_SDK_ROOT." >&2
    exit 1
fi
source /opt/ros/foxy/setup.bash
build="$root/.runtime/insta360/build"
cmake -S "$here/../drivers/insta360" -B "$build" \
    -DCMAKE_CUDA_COMPILER="${CUDACXX:-/usr/local/cuda/bin/nvcc}" \
    -DINSTA360_SDK_ROOT="$sdk" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$root/.runtime/insta360"
cmake --build "$build" --parallel 2
cmake --install "$build"
