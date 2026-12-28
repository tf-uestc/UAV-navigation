#!/usr/bin/env bash
# Dedicated Jetson checkout at $run/project with its own catkin install. No API, no serial devices.
set -eo pipefail
project=$(cd "$(dirname "$0")/../../.." && pwd -P)
run=$(dirname "$project")
base=$(dirname "$run")
if [[ "$1" == --dry-run ]]; then
  echo "local Gazebo Classic, PX4 SITL, mock perception, guarded segment, contact monitor, stop"
  exit 0
fi
[[ "$1" =~ ^(straight|static|long|outside|blocked|dynamic)$ && "$2" =~ ^[a-zA-Z0-9_-]+$ ]]
test "$project" = "$run/project"
test -f "$run/business-install/setup.bash"
test -x "$base/PX4-Autopilot/build/px4_sitl_default/bin/px4"
test -f "$base/ego-planner/install/setup.bash"
test -S /tmp/.X11-unix/X0
test "$(df -Pm "$run"|tail -1|awk '{print $4}')" -gt 4096
test "$(cat /sys/class/thermal/thermal_zone8/temp)" -lt 83000
if pgrep -x 'px4|gzserver|rosmaster|mavros_node|roslaunch' >/dev/null ||
   ss -Hln | grep -E ':(11311|11345|14540|14550|14557|14560|14580)\b' >/dev/null; then
  echo 'occupied simulator or ROS graph' >&2
  exit 3
fi
umask 077
export UAV_ACCEPTANCE_DIR="$run/gazebo" UAV_ACCEPTANCE_BUILD="$run"
export UAV_RUNTIME_CONFIG="$run/runtime.env"
if ! test -e "$run/UAV-navigation"; then ln -s "$project" "$run/UAV-navigation"; fi
test "$(realpath "$run/UAV-navigation")" = "$project"
if ! test -e "$run/ego-install"; then ln -s "$base/ego-planner/install" "$run/ego-install"; fi
test "$(realpath "$run/ego-install")" = "$(realpath "$base/ego-planner/install")"
if ! test -e "$UAV_RUNTIME_CONFIG"; then
  {
    printf 'export UAV_RUNTIME_HOME=%q UAV_ROOT=%q UAV_PROJECT_DIR=%q\n' "$run" "$run" "$project"
    printf 'export UAV_EGO_INSTALL=%q UAV_BUSINESS_INSTALL=%q\n' "$base/ego-planner/install" "$run/business-install"
    printf 'export UAV_EGO_SETUP=%q UAV_BUSINESS_SETUP=%q\n' "$base/ego-planner/install/setup.bash" "$run/business-install/setup.bash"
    printf 'export PX4_AUTOPILOT_DIR=%q\n' "$base/PX4-Autopilot"
    echo 'export UAV_GUI=0 UAV_RENDER_BACKEND=native DISPLAY=:0 OPENBLAS_NUM_THREADS=1'
  } > "$UAV_RUNTIME_CONFIG"
fi
unset VLM_API_KEY UAV_SECRET_ENV UAV_LOC_TEST UAV_ODOM_TOPIC ROS_HOSTNAME
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311 GAZEBO_MASTER_URI=http://127.0.0.1:11345
export UAV_LOCALIZATION=legacy OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cd "$project"
trap 'bash tools/deployment/uav_runtime.sh stop > "$run/logs/$2-stop.log" 2>&1' EXIT
python3 tools/experiments/continuous/resources.py "$run/logs/$2-load.jsonl" \
  bash tools/deployment/run_acceptance_case.sh "$2" "$1" 2.4 1.6 0 accepted
