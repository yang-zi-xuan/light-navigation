#!/usr/bin/env bash
# Only unit tests and isolated ROS fixtures. Never starts a native SDK publisher.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
set +u
source /opt/ros/foxy/setup.bash
source "${G1_DDS_SETUP:-$HOME/cyclonedds_ws/install/setup.bash}"
source ./install/setup.bash
set -u
export ROS_DOMAIN_ID=189 ROS_LOCALHOST_ONLY=1 RUN_ROS_FUSION_TESTS=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>50</MaxAutoParticipantIndex><Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
for package in gcopter navigation_bridge mpc_tracking rog_map map_bridge; do
  test -f "build/$package/CTestTestfile.cmake"
  (cd "build/$package" && ctest --output-on-failure)
done
python3 scripts/test_navigation_launch_config.py
python3 scripts/test_navigation_install.py
python3 scripts/test_controller_selection.py
python3 scripts/test_g1_arm_ctl.py
python3 -m unittest discover -s src/g1_navigation/lidar_fusion/test -v
ROS_DOMAIN_ID=191 RUN_ROS_NATIVE_QUEUE_TESTS=1 \
  python3 src/g1_navigation/lidar_fusion/test/test_native_queue_pipeline.py -v
ROS_DOMAIN_ID=192 RUN_ROS_NATIVE_CONTROL_TESTS=1 \
  python3 src/g1_navigation/lidar_fusion/test/test_native_control_pipeline.py -v
cd "$ROOT/../vln_demo"
export OPENAI_API_KEY=offline-test-key OPENAI_BASE_URL=http://127.0.0.1:9/v1
"${VLN_CODEX_PYTHON:-.venv-codex/bin/python}" -m unittest discover -s tests -v
