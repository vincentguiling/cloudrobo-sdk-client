#!/usr/bin/env bash
# Start hil_bridge on the robot host in policy-only mode (grippers disabled).
#
#   bash scripts/start_bridge.sh
#   bash scripts/start_bridge.sh --ros-args -p policy_timeout:=10.0
#
# The robohub Driver must already be running on the same ROS 2 domain.  The bridge
# runs in the foreground; Ctrl-C stops it.  Only one instance may run at a time:
# the script refuses to start when another hil_bridge is already alive.
# Extra arguments are passed to `ros2 run hil_bridge hil_bridge` after the
# default `--ros-args -p policy_only:=true -p enable_gripper:=false`.
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$SCRIPT_DIR/.." && pwd)

# ROS 2 environment: same values as the live verification on the k10_R host
# (fastrtps, domain 12, LAN DDS profile).  Pre-set variables win; override K10_DIR
# if the hardware workspace lives elsewhere.
K10_DIR=${K10_DIR:-$HOME/wanli_ws/jaka_vla_infra_a5090/src/hardware/jaka_robot/k10_R}
set +u
source /opt/ros/humble/setup.bash
source "$K10_DIR/install/setup.bash"
set -u
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-12}
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}
unset CYCLONEDDS_URI
if [ "$RMW_IMPLEMENTATION" = "rmw_fastrtps_cpp" ]; then
    DDS_XML=${FASTRTPS_DEFAULT_PROFILES_FILE:-$K10_DIR/config/fastdds_remote_lan.xml}
    if [ -f "$DDS_XML" ]; then
        export FASTRTPS_DEFAULT_PROFILES_FILE="$DDS_XML"
    fi
fi

HELP=0
for arg in "$@"; do
    case "$arg" in
        --help | -h) HELP=1 ;;
    esac
done
if [ "$HELP" = 1 ]; then
    exec ros2 run hil_bridge hil_bridge "$@"
fi

if pgrep -f 'hil_bridge/hil_bridge|hil_bridge hil_bridge' >/dev/null 2>&1; then
    echo "start_bridge: hil_bridge is already running; stop it first (pkill -INT -f 'hil_bridge/hil_bridge|hil_bridge hil_bridge')" >&2
    pgrep -af 'hil_bridge/hil_bridge|hil_bridge hil_bridge' | head -3 >&2 || true
    exit 1
fi

echo "[start_bridge] root=$ROOT"
echo "[start_bridge] ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo "[start_bridge] policy_only=true enable_gripper=false; Ctrl-C stops the bridge"

exec ros2 run hil_bridge hil_bridge --ros-args -p policy_only:=true -p enable_gripper:=false "$@"
