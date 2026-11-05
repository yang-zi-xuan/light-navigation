#!/usr/bin/env bash
set -euo pipefail
pocket_source_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
pocket_repo_dir="$(cd -- "$pocket_source_dir/../../.." && pwd)"
pocket_build_dir="$pocket_repo_dir/build/pocket3_roll"
mkdir -p -- "$pocket_build_dir"
cp -- "$pocket_source_dir/pocket3_roll.c" "$pocket_source_dir/Makefile" "$pocket_build_dir/"
make -C "$pocket_build_dir"
modinfo "$pocket_build_dir/pocket3_roll.ko"
