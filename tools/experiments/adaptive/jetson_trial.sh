#!/usr/bin/env bash
# Run from an isolated install (see docs/adaptive), with no preexisting sim or FCU.
set -eo pipefail
d="$(pwd -P)"
test -f "$d/runtime.env" && test -d "$d/session-state" || exit 2
export UAV_RUNTIME_CONFIG="$d/runtime.env"
source "$UAV_RUNTIME_CONFIG"
test "$UAV_RUNTIME_HOME" = "$d"
test "$(realpath "$UAV_PROJECT_DIR")" = "$d/project"
export PHASE2_SITL_INSTALL="$d" UAV_SIM_BUDGET_FILE="$d/budget.jsonl"
test -f "$UAV_SIM_BUDGET_FILE"
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1
export PYTHONUTF8=1 UAV_SIM_RECORD=1
if pgrep -x 'px4|gzserver|gzclient|mavros_node|rosmaster' >/dev/null ||
   ss -Hln | grep -E ':(11311|14540|14557|14560)\b' >/dev/null; then
  echo 'ROS or simulator already in use'
  exit 3
fi
test "$(df -Pk . | tail -n1 | awk '{print $4}')" -gt 4194304 || exit 4
test "$(cat /sys/class/thermal/thermal_zone8/temp)" -lt 83000 || exit 5
out="$d/trials/${1:?specify a fresh trial id}"
shift
mkdir -p "$d/trials"
mkdir "$out"
date +%s >"$out/start"
cd "$d/project"
git rev-parse HEAD >"$out/revision"
printf '%q ' "$@" > "$out/command"
tegrastats --interval 2000 >"$out/resources.txt" 2>"$out/tegra.log" &
meter=$!
trap 'kill -TERM "$meter" 2>/dev/null || true' EXIT
rc=0
/usr/bin/python3 run.py --platform gazebo --policy A --out "$out/data" "$@" >"$out/run.log" 2>&1 || rc=$?
date +%s >"$out/end"
echo "$rc" >"$out/rc"
bash tools/deployment/uav_runtime.sh stop >"$out/stop.log" 2>&1 || exit 6
echo done >"$out/complete"
exit "$rc"
