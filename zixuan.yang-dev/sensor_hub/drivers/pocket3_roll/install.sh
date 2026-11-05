#!/usr/bin/env bash
set -euo pipefail
if [[ "$EUID" -ne 0 ]]; then
  printf '%s\n' 'Run this installer with sudo after building the helper.' >&2
  exit 1
fi
pocket_source_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
pocket_repo_dir="$(cd -- "$pocket_source_dir/../../.." && pwd)"
pocket_module="$pocket_repo_dir/build/pocket3_roll/pocket3_roll.ko"
pocket_kernel="$(uname -r)"
[[ "$(modinfo -F name "$pocket_module")" == 'pocket3_roll' ]]
[[ "$(modinfo -F vermagic "$pocket_module")" == "$pocket_kernel "* ]]
install -d -m 755 "/lib/modules/$pocket_kernel/extra" /etc/modules-load.d
install -m 644 "$pocket_module" "/lib/modules/$pocket_kernel/extra/pocket3_roll.ko"
depmod -a "$pocket_kernel"
printf '%s\n' '# Read-only Pocket 3 standard UVC roll feedback; leaves uvcvideo bound.' 'pocket3_roll' > /etc/modules-load.d/sensor-hub-pocket3-roll.conf
chmod 644 /etc/modules-load.d/sensor-hub-pocket3-roll.conf
modprobe pocket3_roll
ls -l /dev/pocket3_roll
