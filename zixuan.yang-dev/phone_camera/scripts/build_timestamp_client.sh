#!/usr/bin/env bash
set -euo pipefail
camera_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
project_dir=$(cd -- "$camera_dir/../.." && pwd -P)
output_dir="$project_dir/.runtime/phone-camera"
source_dir="$camera_dir/../phone-camera/source"
tools_dir=${ASTRA_PHONE_BUILD_TOOLS:-"$output_dir/tools"}
export PATH="$tools_dir/bin:$PATH"
export PYTHONPATH="$tools_dir${PYTHONPATH:+:$PYTHONPATH}"
command -v meson >/dev/null || { echo 'Camera client requires meson in PATH or ASTRA_PHONE_BUILD_TOOLS.' >&2; exit 1; }
command -v ninja >/dev/null || { echo 'Camera client requires ninja in PATH or ASTRA_PHONE_BUILD_TOOLS.' >&2; exit 1; }
mkdir -p "$output_dir/bin"
if [[ ! -f "$output_dir/build/build.ninja" ]]; then
  meson setup "$output_dir/build" "$source_dir" --buildtype=release -Dcompile_server=false \
    "-Dprebuilt_server=$camera_dir/bin/scrcpy-server" "-Dc_args=['-I$camera_dir/../phone-camera/compat']"
fi
ninja -C "$output_dir/build" -j2 app/scrcpy
install -m 755 "$output_dir/build/app/scrcpy" "$output_dir/bin/scrcpy"
