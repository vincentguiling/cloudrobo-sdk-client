#!/usr/bin/env bash
# Start the R2C edge client for the JAKA Kargo (k10_R) robot on the robot host.
#
#   bash scripts/start_r2c.sh                 # dry run: config as checked in (dry_run: true)
#   bash scripts/start_r2c.sh --live          # live: publish policy actions (dry_run flipped to false)
#   bash scripts/start_r2c.sh --help          # extra arguments are passed to cloudroboclient
#
# The client runs in the foreground; Ctrl-C stops it.  It can be started from the
# repository root or from this directory.  Before --live the robohub Driver and
# hil_bridge must be running on the same ROS 2 domain (see ../README.md); the
# robot_config.yaml itself is never modified: --live uses a temporary copy with
# both dry_run flags set to false and removes it on exit.
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$SCRIPT_DIR/.." && pwd)
for _ in 1 2 3 4 5 6; do
    if [ -d "$ROOT/packages/cloudrobo-r2c/src" ] &&
        [ -f "$ROOT/packages/cloudrobo-r2c/examples/jaka_kargo/config/robot_config.yaml" ]; then
        break
    fi
    ROOT=$(cd "$ROOT/.." && pwd)
done
CONFIG="$ROOT/packages/cloudrobo-r2c/examples/jaka_kargo/config/robot_config.yaml"
if [ ! -f "$CONFIG" ]; then
    echo "start_r2c: cannot find $CONFIG (run this script from the cloudrobo-sdk-client checkout)" >&2
    exit 1
fi

LIVE=0
ARGS=()
for arg in "$@"; do
    if [ "$arg" = "--live" ]; then
        LIVE=1
    else
        ARGS+=("$arg")
    fi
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

export PYTHONPATH="$ROOT/packages/cloudrobo-r2c/src${PYTHONPATH:+:$PYTHONPATH}"
PYTHON="$ROOT/.venv/bin/python"
if [ ! -x "$PYTHON" ]; then
    PYTHON=$(command -v python3)
fi

CONFIG_TO_USE="$CONFIG"
TMP_CONFIG=""
cleanup() {
    if [ -n "$TMP_CONFIG" ]; then
        rm -f "$TMP_CONFIG"
    fi
}
trap cleanup EXIT
if [ "$LIVE" = 1 ]; then
    # Keep the temporary copy next to the real config so relative paths still resolve.
    TMP_CONFIG="${CONFIG%.yaml}.live.$$.yaml"
    sed -e 's/^  dry_run: true/  dry_run: false/' -e 's/^    dry_run: true/    dry_run: false/' \
        "$CONFIG" >"$TMP_CONFIG"
    CONFIG_TO_USE="$TMP_CONFIG"
    echo "[start_r2c] live: dry_run=false ($(grep -c 'dry_run: false' "$CONFIG_TO_USE") flags)"
else
    echo "[start_r2c] dry run: robot_config.yaml as checked in ($(grep -c 'dry_run: true' "$CONFIG_TO_USE") flags stay true; use --live to publish)"
fi

echo "[start_r2c] root=$ROOT"
echo "[start_r2c] ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo "[start_r2c] config=$CONFIG_TO_USE"

set +e
"$PYTHON" -u -m cloudrobo_r2c.cloudroboclient --robot-config "$CONFIG_TO_USE" ${ARGS[@]+"${ARGS[@]}"}
STATUS=$?
set -e
exit "$STATUS"
