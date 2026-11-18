#!/usr/bin/env bash
set -euo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
runtime="$repo/.runtime/unitree-arm-ik"
xr_version=7e5026e4732cf166bcd1210d7958a75575d5fc95
ros_version=157ff950351e5f535e03c5d85a16b7d594b3dbcc
mkdir -p "$runtime/"{micromamba,models}
staging="$(mktemp -d "$runtime/bootstrap.XXXXXXXX")"
trap 'rm -rf -- "$staging"' EXIT

get_file() {
    local url=$1 output=$2 expected=$3
    curl --retry 3 -fsSL "$url" -o "$output"
    printf '%s  %s\n' "$expected" "$output" | sha256sum -c -
}

if [[ ! -x "$runtime/env/bin/python" ]] || ! "$runtime/env/bin/python" -c \
    'import casadi, numpy, pinocchio; from pinocchio import casadi as cpin; assert (pinocchio.__version__, casadi.__version__, numpy.__version__) == ("3.1.0", "3.6.7", "1.26.4")'; then
    if [[ $(uname -m) != aarch64 ]]; then
        echo "This bootstrap targets the G1 development host (Linux ARM64)." >&2
        exit 2
    fi
    if [[ ! -x "$runtime/micromamba/bin/micromamba" ]]; then
        curl --retry 3 -fsSL https://micro.mamba.pm/api/micromamba/linux-aarch64/2.3.3 |
            tar -xj -C "$staging" bin/micromamba
        printf '%s  %s\n' 0289350c2c89f7410554041e25b444cce30df326b227e70ead3e4a1e0b316286 \
            "$staging/bin/micromamba" | sha256sum -c -
        mv -- "$staging/bin" "$runtime/micromamba/"
    fi
    mamba_action=create
    if [[ -d "$runtime/env/conda-meta" ]]; then
        mamba_action=install
    fi
    MAMBA_ROOT_PREFIX="$runtime/mamba" "$runtime/micromamba/bin/micromamba" "$mamba_action" \
        --yes --prefix "$runtime/env" --override-channels -c conda-forge \
        python=3.10 pinocchio=3.1.0 casadi=3.6.7 numpy=1.26.4
fi

source_url="https://raw.githubusercontent.com/unitreerobotics/xr_teleoperate/$xr_version"
model_url="https://raw.githubusercontent.com/unitreerobotics/unitree_ros/$ros_version"
source_dir="$staging/source"
mkdir -p "$source_dir/teleop/"{robot_control,utils}
get_file "$source_url/teleop/robot_control/robot_arm_ik.py" \
    "$source_dir/teleop/robot_control/robot_arm_ik.py" 42ea931d75ef70f67e55b7a61cf50cd7164dd1cef9ce83b8309ba7d144315250
get_file "$source_url/teleop/utils/weighted_moving_filter.py" \
    "$source_dir/teleop/utils/weighted_moving_filter.py" 48d914f37de405351d327b9712a36c013f8375d550258fecbdd37997e526308b
curl --retry 3 -fsSL "$source_url/LICENSE" -o "$source_dir/LICENSE.xr_teleoperate"
curl --retry 3 -fsSL "$model_url/LICENSE" -o "$staging/LICENSE.unitree_ros"
urdf=g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf
get_file "$model_url/robots/g1_description/$urdf" "$staging/$urdf" \
    e2b2d6bfe58f6b8d57b9f28df9ad9e5e5d0ea728f562e925b8b1482a902b6ff3
patch --batch --fuzz=0 -p1 -d "$source_dir" < "$repo/vln_demo/scripts/unitree_g1_ik.patch"

mkdir -p "$runtime/source/teleop/"{robot_control,utils}
mv -- "$source_dir/teleop/robot_control/robot_arm_ik.py" "$runtime/source/teleop/robot_control/"
mv -- "$source_dir/teleop/utils/weighted_moving_filter.py" "$runtime/source/teleop/utils/"
mv -- "$source_dir/LICENSE.xr_teleoperate" "$runtime/source/"
mv -- "$staging/$urdf" "$staging/LICENSE.unitree_ros" "$runtime/models/"
printf 'Unitree G1 IK Python: %s\n' "$runtime/env/bin/python"
