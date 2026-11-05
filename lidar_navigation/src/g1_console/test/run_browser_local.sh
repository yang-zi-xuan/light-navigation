#!/usr/bin/env bash
set -eu
source /opt/ros/jazzy/setup.bash
source /mnt/c/Users/23896/Desktop/study/G1_of_Astra/G1_of_Astra_ws/install/console-validation/setup.bash
export ROS_DOMAIN_ID=225 ROS_LOCALHOST_ONLY=1
cd /mnt/c/Users/23896/Desktop/study/G1_of_Astra/G1_of_Astra_ws/src/g1_console
py=/home/qy-dream/.local/share/bpx-console-toolchain/python/bin/python
"$py" /mnt/c/Users/23896/.codex/skills/webapp-testing/scripts/with_server.py --server "$py -m g1_console.server" --port 8875 -- "$py" test/browser_real.py --output test/artifacts/browser-observe
