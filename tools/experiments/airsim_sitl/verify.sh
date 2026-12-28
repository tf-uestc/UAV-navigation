#!/usr/bin/env bash
# Dedicated Jetson SITL installation. Never source real-device or PX4 hardware profiles.
set -eo pipefail
cd "$(dirname "$0")"
base="${SIM_HOME:-$HOME/.local/share/uav-sim}"
records="${A4_RECORDS:-$base/adaptive-1226/replay-a4}"
if pgrep -x 'px4|mavros_node|rosmaster|ego_planner_nod|roslaunch' >/dev/null; then
    echo "Use an idle simulation host. Existing sessions will not be stopped." >&2
    exit 2
fi
source /opt/ros/noetic/setup.bash
source "${EGO_SETUP:-$base/ego-planner/devel/setup.bash}" --extend
source "${PROJECT_SETUP:-$base/adaptive-1226/business-install/setup.bash}" --extend
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
python3 -m unittest test_probe
python3 bridge.py "$records"
python3 check_ros.py "$records/CabinLake-A4-0/step-000" wall
python3 check_px4.py "${PX4_BUILD:-$base/PX4-Autopilot/build/px4_sitl_default}" --joint
sha256sum *.py *.launch *.cpp verify.sh
if pgrep -x 'px4|mavros_node|rosmaster|ego_planner_nod|roslaunch' >/dev/null; then
    echo "Review remaining simulator processes" >&2
    exit 3
fi
echo "simulation processes cleared"
