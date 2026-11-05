# Source this file to set up the laptop deployment environment:
#     source setup_env.sh
# It wires up: ROS2 Humble + unitree msgs + the selected DDS RMW + the
# project venv + crc_module on PYTHONPATH. CycloneDDS defaults to the robot NIC.

HIKING_WILD_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HIKING_NETWORK_INTERFACE="${HIKING_NETWORK_INTERFACE:-enx6c1ff7cf9f63}"
HIKING_UNITREE_WS="${HIKING_UNITREE_WS:-$HIKING_WILD_DIR/unitree_ros2/cyclonedds_ws}"
HIKING_VENV="${HIKING_VENV:-$HIKING_WILD_DIR/.venv}"
HIKING_RMW_IMPLEMENTATION="${HIKING_RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

source /opt/ros/humble/setup.bash
source "$HIKING_UNITREE_WS/install/setup.bash"

export RMW_IMPLEMENTATION="$HIKING_RMW_IMPLEMENTATION"
if [ "$RMW_IMPLEMENTATION" = "rmw_cyclonedds_cpp" ]; then
    # Bind DDS to the USB-ethernet adapter that connects to the G1 (192.168.123.x)
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces>
        <NetworkInterface name=\"$HIKING_NETWORK_INTERFACE\" priority=\"default\" multicast=\"default\"/>
    </Interfaces></General></Domain></CycloneDDS>"
fi

# crc_module.so lives in instinct_onboard/scripts
export PYTHONPATH="$HIKING_WILD_DIR/instinct_onboard/scripts:$PYTHONPATH"

# Default checkpoint paths — entry scripts and real_time_img read these,
# so --logdir/--standdir can be omitted on the command line.
export INSTINCT_LOGDIR="$HIKING_WILD_DIR/hiking-in-the-wild_Data&Model/data&model/checkpoints/parkour_onboard_preview_stair"
export INSTINCT_STANDDIR="$HIKING_WILD_DIR/hiking-in-the-wild_Data&Model/data&model/checkpoints/stand_onboard"

source "$HIKING_VENV/bin/activate"

echo "[setup_env] ready: ROS2 humble + unitree msgs + $RMW_IMPLEMENTATION + venv(python $(python --version 2>&1 | cut -d' ' -f2))"
