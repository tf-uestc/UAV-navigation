#!/usr/bin/env bash
# Experiment wrapper for the existing install06 Gazebo SITL fixture on AutoDL.
set -eo pipefail
proj="$(cd "$(dirname "$0")/../.." && pwd)"
build="${PHASE2_SITL_INSTALL:-/root/autodl-tmp/uav/validation/combined-20261126/install06}"
dest="${1:?new experiment directory}"
shift
loc_test=""
if [[ -n "${UAV_LOC_TEST:-}" ]]; then
  echo "Unset UAV_LOC_TEST and use run.py --localization-test" >&2; exit 2
fi
if [[ "${1:-}" == --localization-test ]]; then
  [[ $# == 2 && "${UAV_LOCALIZATION:-}" == fast_livo && "${UAV_IMU:-}" == internal &&
     "${PHASE2_POLICY:-}" == A && "${PHASE2_CORE:-}" == cold && "${PHASE2_LAYOUT:-}" == left &&
     "${PHASE2_CONDITION:-}" == clear && "${PHASE2_ROOM_SEED:-}" == 241 ]] || exit 2
  case "$2/${PHASE2_SCENE:-}" in
    sequence/two_room_backpacks|landing/warehouse|landing/two_room_backpacks|landing-pad/warehouse|landing-pad/two_room_backpacks) loc_test=$2 ;;
    *) echo "Invalid localization test or scene" >&2; exit 2 ;;
  esac
  shift 2
fi
readonly loc_test
mkdir "$dest"
exec 9>/tmp/uav-phase2-sitl-11311.lock
flock -n 9 || { echo "Another SITL trial owns the simulator" >&2; exit 1; }
export UAV_RUNTIME_CONFIG="$build/runtime.env"
entry="$build/UAV-navigation/tools/deployment/uav_runtime.sh"
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
unset PYTHONHOME PYTHONPATH CMAKE_PREFIX_PATH ROS_PACKAGE_PATH
source /opt/ros/noetic/setup.bash
source "$build/business-install/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1
ground() {
  timeout 6 rostopic echo -n1 /mavros/state | grep -q '^armed: False' &&
  timeout 6 rostopic echo -n1 /mavros/extended_state | grep -q '^landed_state: 1'
}
if ! ground; then
  if ! timeout 4 rostopic list >/dev/null 2>&1; then
    bash "$entry" start >"$dest/recover-core.json" 2>&1 || true
  elif ! timeout 6 rostopic echo -n1 /clock >/dev/null 2>&1; then
    # Half-dead core (roscore/px4 alive, Gazebo dead): entry stop/start refuse to
    # reset it, so tear down the recorded sim process group, then cold start.
    /usr/bin/python3 - "$build" >"$dest/recover-teardown.json" 2>&1 <<'PY' || true
import json, os, signal, sys, time
from pathlib import Path
state = Path(sys.argv[1]) / 'session-state'
done = []
for role in ('mission', 'sim'):
    p = state / (role + '.json')
    if not p.exists():
        continue
    rec = json.loads(p.read_text()); pid = int(rec['pid'])
    try:
        os.killpg(pid, signal.SIGTERM)
    except (ProcessLookupError, PermissionError):
        try: os.kill(pid, signal.SIGTERM)
        except ProcessLookupError: pass
    for _ in range(80):
        try: os.kill(pid, 0)
        except ProcessLookupError: break
        time.sleep(.2)
    else:
        try: os.killpg(pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError): pass
    time.sleep(1)
    p.unlink()
    done.append(role)
print(json.dumps(dict(torn_down=done)))
PY
    bash "$entry" start >"$dest/recover-core.json" 2>&1 || true
  fi
  if ! ground; then echo 'Start only from a verified grounded Gazebo instance'; exit 1; fi
fi
boot=${PHASE2_CORE:-cold}
echo "$boot" >"$dest/boot.txt"
git -C "$proj" rev-parse HEAD >"$dest/commit.txt"
(cd "$proj" && sha256sum tools/phase2/*.py tools/phase2/*.sh run.py configs/*.yaml navigation_core/*.py navigation_core/*/*.py adapters/gazebo/*.py benchmarks/gazebo/*.py) >"$dest/source-sha256.txt"
if [[ "$boot" == warm ]]; then
  /usr/bin/python3 "$proj/tools/phase2/install_scene.py" --reset-grounded >"$dest/reset.log"
elif [[ "$boot" == cold ]]; then
bash "$entry" stop >"$dest/stop.json"
bash "$entry" start >"$dest/start.json"
px4log="$(/usr/bin/python3 -c 'import json,sys,pathlib; print(pathlib.Path(json.load(open(sys.argv[1]))["owner"]["log"]).with_name("px4.log"))' "$dest/start.json")"
ready=0
for i in {1..90}; do if grep -q "Ready for takeoff" "$px4log"; then ready=1; break; fi; sleep 1; done
test "$ready" = 1
else
  echo "Unknown core mode" >&2; exit 2
fi
source "$build/runtime.env"
unset UAV_ODOM_TOPIC UAV_CAM_FOCAL
case "${PHASE2_LAYOUT:-right}" in
  right) layout_args=(--held-out --mirror);;
  left) layout_args=(--held-out);;
  *) echo "Unknown experiment layout" >&2; exit 2;;
esac
printf "%s\n" "${PHASE2_LAYOUT:-right}" > "$dest/layout.txt"
fixture=warehouse
if [[ -n "${PHASE2_ROOM_KIND:-}" ]]; then
  fixture=rooms
  layout_args=(--kind "$PHASE2_ROOM_KIND" --seed "${PHASE2_ROOM_SEED:-0}")
  if [[ "${PHASE2_LAYOUT:-right}" == right ]]; then layout_args+=(--mirror); fi
fi
if [[ -n "${PHASE2_SCENE:-}" ]]; then
  case "$PHASE2_SCENE" in
    warehouse) ;;
    two_room_backpacks|adjacent_room_backpack|three_room_backpacks|same_room_backpacks|blind_corner_backpacks)
      [[ "$boot" == cold ]] || { echo 'Named room scenes require a fresh world'; exit 2; }
      fixture=rooms
      layout_args=(--scene "$PHASE2_SCENE" --seed "${PHASE2_ROOM_SEED:-241}" --condition "${PHASE2_CONDITION:-clear}")
      if [[ "${PHASE2_LAYOUT:-right}" == right ]]; then layout_args+=(--mirror); fi ;;
    *) echo 'Unknown named scene'; exit 2 ;;
  esac
fi
if [[ "$boot" == warm ]]; then layout_args+=(--replace); fi
/usr/bin/python3 "$proj/tools/phase2/install_scene.py" "${layout_args[@]}" >"$dest/world.log"
localizer=""; recorder=""
if [[ "${UAV_LOCALIZATION:-legacy}" != legacy ]]; then
  test "$boot" = cold
  export UAV_ODOM_TOPIC=/uav/localization/odom
  /usr/bin/python3 "$proj/tools/localization/start.py" "$dest" "$UAV_LOCALIZATION" >"$dest/localization.log" 2>&1 &
  localizer=$!
  trap 'kill -INT "$localizer" 2>/dev/null || true' EXIT
  for i in {1..180}; do
    kill -0 "$localizer"
    test ! -f "$dest/localization-ready" || break
    sleep .25
  done
  test -f "$dest/localization-ready"
  /usr/bin/python3 "$proj/tools/localization/record.py" "$dest" >"$dest/record.log" 2>&1 &
  recorder=$!
  trap 'kill -INT "$localizer" "$recorder" 2>/dev/null || true' EXIT
  for i in {1..80}; do
    kill -0 "$recorder"
    test ! -s "$dest/focal" || break
    sleep .25
  done
  test -s "$dest/focal"
  export UAV_CAM_FOCAL="$(cat "$dest/focal")"
  (cd "$proj" && sha256sum adapters/localization/*.py tools/localization/*.{py,sh} simulation/localization/*.cpp configs/localization/*.yaml) >>"$dest/source-sha256.txt"
fi
if [[ -z "$loc_test" ]]; then
  set -a
  source "$UAV_SECRET_ENV"
  if [[ -n "${PHASE2_MODEL_OVERRIDE:-}" ]]; then export VLM_MODEL="$PHASE2_MODEL_OVERRIDE"; fi
  set +a
fi
if [[ -n "${PHASE2_POLICY:-}" ]]; then
  export PHASE2_CALL_LEDGER="$dest/provider.jsonl"
  export PYTHONPATH="$proj/tools/phase2/trial_meter:${PYTHONPATH:-}"
  touch "$PHASE2_CALL_LEDGER"
  if [[ -n "${UAV_SIM_BUDGET_FILE:-}" ]]; then
    test -f "$UAV_SIM_BUDGET_FILE"
    /usr/bin/python3 -c 'import requests, spending_guard, os; assert requests.Session.uav_trial_meter and os.environ["VLM_MODEL"] == spending_guard.MODEL'
  fi
fi
detector=true
if [[ -n "$loc_test" ]]; then detector=false; fi
roslaunch uav_vln_bringup segment_verified.launch with_detector:="$detector" standoff:=2.4 height:=1.6 require_known_space:=true require_sitl_heading:=true >"$dest/launch.log" 2>&1 &
launch=$!
contacts=""; images=""; truth=""; event=""; movie=""
cleanup() {
  trap - EXIT
  if ! ground; then
    bash "$entry" land >"$dest/cleanup-land.json" 2>&1 || true
    for i in {1..20}; do if ground; then break; fi; sleep 1; done
  fi
  if ground; then
    kill -TERM "$launch" 2>/dev/null || true
    wait "$launch" || true
    echo 'landed and disarmed' >"$dest/ground.txt"
    for pid in "$recorder" "$localizer"; do
      if test -n "$pid"; then kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true; fi
    done
  else
    echo 'Landing unconfirmed, leaving executor running' >&2
  fi
  for proc in "$contacts" "$images" "$truth" "$event" "$movie"; do if test -n "$proc"; then kill -TERM "$proc" 2>/dev/null || true; wait "$proc" || true; fi; done
}
trap cleanup EXIT
if [[ "${UAV_SIM_RECORD:-0}" == 1 ]]; then
  /usr/bin/python3 "$proj/tools/experiments/adaptive/camera_record.py" "$dest" >"$dest/movie.log" 2>&1 &
  movie=$!
fi
if [[ "${PHASE2_SCENE:-}" == two_room_backpacks ]]; then
  export PHASE2_OBSERVATION_BARRIER="$dest"
  /usr/bin/python3 "$proj/tools/phase2/scene_event_monitor.py" "$dest" "${PHASE2_CONDITION:-clear}" "${PHASE2_ROOM_SEED:-241}" "${PHASE2_LAYOUT:-right}" >"$dest/event.log" 2>&1 &
  event=$!
fi
if [[ "$fixture" == rooms ]]; then
  /usr/bin/python3 "$proj/tools/phase2/room_observer.py" "$dest" >"$dest/observer.log" 2>&1 &
  truth=$!
  for i in {1..40}; do test -f "$dest/truth-ready" && break; sleep .25; done
  test -f "$dest/truth-ready"
fi
/usr/bin/python3 "$proj/tools/deployment/record_physics_contacts.py" --out "$dest" --model carton_shelf >"$dest/contact.log" 2>&1 &
contacts=$!
/usr/bin/python3 "$proj/tools/deployment/record_detection_frames.py" --out "$dest/detections" >"$dest/frames.log" 2>&1 &
images=$!
for i in {1..60}; do test -e "$dest/contacts-ready.json" && break; sleep .25; done
test -f "$dest/contacts-ready.json"
trial_script="${PHASE2_WAREHOUSE_SRC:-$proj}/tools/phase2/flight_trial.py"
if [[ "$fixture" == rooms ]]; then trial_script="$proj/tools/phase2/room_trial.py"; fi
if [[ "${PHASE2_QUALIFY:-0}" == 1 ]]; then trial_script="$proj/tools/phase2/qualify_backpacks.py"; fi
if [[ -n "$loc_test" ]]; then
  trial_script="$proj/tools/localization/trajectory.py"
  set -- "$loc_test"
fi
timer=()
if [[ -n "${PHASE2_WALL_LIMIT:-}" ]]; then
  timer=(timeout --signal=INT --kill-after=90 "${PHASE2_WALL_LIMIT}s")
fi
"${timer[@]}" /usr/bin/python3 -u "$trial_script" "$dest/run" "$@" >"$dest/trial.log" 2>&1
