#!/usr/bin/env bash
# Start the k10_R robohub Driver in rlt (policy) mode on the robot host.
#
#   bash scripts/start_driver.sh
#   bash scripts/start_driver.sh --robot-ip 192.168.3.204 --edg-ip 192.168.3.6 --edg-port 10011
#
# The Driver logs in, powers on and enables the robot: make sure the area is clear
# and the emergency stop is reachable.  It runs in the foreground; Ctrl-C stops it
# (the robot is not powered off by stopping the Driver).  Defaults are the field
# values; JAKA_ROBOT_IP / JAKA_EDG_LOCAL_IP / JAKA_EDG_PORT also override them.
# The launch is the example's launch/jaka_kargo_rlt_driver.launch.py: rlt mode,
# 500 Hz policy servo tick, 0.1 s extrapolation, 10-slot policy buffer.
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$SCRIPT_DIR/.." && pwd)
for _ in 1 2 3 4 5 6; do
    if [ -f "$ROOT/packages/cloudrobo-r2c/examples/jaka_kargo/launch/jaka_kargo_rlt_driver.launch.py" ]; then
        break
    fi
    ROOT=$(cd "$ROOT/.." && pwd)
done
LAUNCH="$ROOT/packages/cloudrobo-r2c/examples/jaka_kargo/launch/jaka_kargo_rlt_driver.launch.py"
if [ ! -f "$LAUNCH" ]; then
    echo "start_driver: cannot find $LAUNCH (run this script from the cloudrobo-sdk-client checkout)" >&2
    exit 1
fi

ROBOT_IP=${JAKA_ROBOT_IP:-192.168.3.204}
EDG_IP=${JAKA_EDG_LOCAL_IP:-192.168.3.6}
EDG_PORT=${JAKA_EDG_PORT:-10011}
EXTRA=()
while [ $# -gt 0 ]; do
    case "$1" in
        --robot-ip) ROBOT_IP=$2; shift 2 ;;
        --robot-ip=*) ROBOT_IP=${1#*=}; shift ;;
        --edg-ip) EDG_IP=$2; shift 2 ;;
        --edg-ip=*) EDG_IP=${1#*=}; shift ;;
        --edg-port) EDG_PORT=$2; shift 2 ;;
        --edg-port=*) EDG_PORT=${1#*=}; shift ;;
        *) EXTRA+=("$1"); shift ;;
    esac
done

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
for arg in ${EXTRA[@]+"${EXTRA[@]}"}; do
    case "$arg" in
        --help | -h | --show-args) HELP=1 ;;
    esac
done
if [ "$HELP" = 0 ] && pgrep -f jaka_rlt_driver_node >/dev/null 2>&1; then
    echo "start_driver: jaka_rlt_driver_node is already running; stop it first (pgrep -af jaka_rlt_driver_node)" >&2
    exit 1
fi

echo "[start_driver] root=$ROOT"
echo "[start_driver] ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo "[start_driver] robot_ip=$ROBOT_IP edg_local_ip=$EDG_IP edg_port=$EDG_PORT"
echo "[start_driver] starting the robot (login, power-on, enable); Ctrl-C stops the Driver"

exec ros2 launch "$LAUNCH" robot_ip:="$ROBOT_IP" edg_local_ip:="$EDG_IP" edg_port:="$EDG_PORT" ${EXTRA[@]+"${EXTRA[@]}"}
